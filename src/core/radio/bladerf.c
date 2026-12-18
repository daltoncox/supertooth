#include "bladerf.h"
#include "radio_backend.h"
#include "flag_util.h"

#include <libbladeRF.h>

#include <complex.h>
#include <pthread.h>
#include <stdatomic.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* Sync-stream tuning: 128 internal buffers x 32768 samples (~52 ms at
 * 80 Msps, 8 MB in SC8) with 32 transfers in flight, while each
 * bladerf_sync_rx() call below asks for an RF-chunk-sized gulp (see
 * SAMPLE_BLOCK_RADIO_CHUNK_SAMPLES). The stream is read without metadata,
 * so an overrun is silent: libbladeRF discards the in-flight transfers and
 * the sample count (the receiver's timeline) falls behind, shifting every
 * piconet's recovered clock. The old 16 x 8192 (~1.6 ms) overran a few
 * times per second under live 79-channel DSP load; this depth measured 0
 * overruns. Timeouts are generous; a wedged device must surface as an
 * error, not a hang. */
#define BLADERF_NUM_BUFFERS 128u
#define BLADERF_BUFFER_SIZE 32768u
#define BLADERF_NUM_TRANSFERS 32u
#define BLADERF_STREAM_TIMEOUT_MS 4000u
#define BLADERF_RX_TIMEOUT_MS 4000u

/* AD9361 native ceiling in 16-bit mode (61.44 Msps). Anything above this
 * (in practice the 80 Msps full-band capture) autoswitches to 8-bit
 * SC8_Q7 samples with the AD9361 oversample feature (libbladeRF >= 2.5.0,
 * FW >= 2.4.0, FPGA >= 0.15.0; up to 122.88 Msps). At 80 Msps the 16-bit
 * stream would need ~320 MB/s over USB3; the 8-bit stream needs ~160 MB/s,
 * which fits. Bit depth halves (same as HackRF's native 8 bits), but the
 * full 79-channel band becomes reachable. */
#define BLADERF_SC16_MAX_SAMPLE_RATE_HZ 61440000u

/* The 8-bit oversample path needs libbladeRF >= 2.5.0 (SC8_Q7 formats +
 * bladerf_enable_feature); enforced at configure time (see
 * src/core/CMakeLists.txt) with this compile-time backstop for
 * hand-rolled include paths. */
#if !defined(LIBBLADERF_API_VERSION) || (LIBBLADERF_API_VERSION < 0x02050000)
#error "libbladeRF >= 2.5.0 required (8-bit SC8_Q7 + oversample support)"
#endif

typedef struct
{
    struct bladerf *device;
    sample_dispatcher_t *dispatcher;
    int debug_enabled;
    uint64_t samples_received;

    pthread_t thread;
    int thread_running;
    _Atomic unsigned int stop_requested;

    /* Latched at configure time (the RX thread only reads). */
    int use_sc8;
} bladerf_radio_t;

/* SC16_Q11: 12-bit samples in int16, [-2048, 2047] -> [-1.0, 1.0). */
static void bladerf_convert_iq16(float complex *dst, const void *src,
                                 unsigned int first, unsigned int n)
{
    const int16_t *s = (const int16_t *)src + 2u * first;
    for (unsigned int i = 0u; i < n; i++)
        dst[i] = s[2u * i] / 2048.0f + (s[2u * i + 1u] / 2048.0f) * _Complex_I;
}

static void *bladerf_rx_thread(void *arg)
{
    bladerf_radio_t *radio = (bladerf_radio_t *)arg;
    void *buf = NULL;
    /* One gulp per sync call: matches the dispatcher chunk size so each
     * transfer fans out to exactly one RF block in the common case. */
    const unsigned int gulp = SAMPLE_BLOCK_RADIO_CHUNK_SAMPLES;
    unsigned long iters = 0u;
    int use_sc8;

    if (!radio)
        return NULL;

    /* Latched at configure time; copy locally so the loop has no shared
     * read per iteration. Allocate the SC16 size (4 bytes/sample); the
     * SC8 path (2 bytes/sample) reuses the same buffer. */
    use_sc8 = radio->use_sc8;
    buf = malloc(sizeof(int16_t) * 2u * gulp);
    if (!buf)
    {
        fprintf(stderr, "[bladerf] RX thread: out of memory\n");
        return NULL;
    }

    while (!flag_is_set(&radio->stop_requested))
    {
        int status = bladerf_sync_rx(radio->device, buf, gulp, NULL,
                                     BLADERF_RX_TIMEOUT_MS);
        if (flag_is_set(&radio->stop_requested))
            break;
        if (status != 0)
        {
            /* Timeouts happen on idle bands; log sparingly and keep going.
             * Anything else is likely fatal (unplugged, FPGA wedged). */
            if (status == BLADERF_ERR_TIMEOUT)
            {
                if (radio->debug_enabled && (iters++ % 200u) == 0u)
                    fprintf(stderr, "[bladerf] sync_rx timeout (%lu)\n",
                            iters);
                continue;
            }
            fprintf(stderr, "[bladerf] sync_rx failed: %s\n",
                    bladerf_strerror(status));
            break;
        }
        /* Separate converters keep the per-sample hot path free of a
         * format branch at 80 Msps. */
        if (radio_push_live(radio->dispatcher, &radio->samples_received, buf,
                            gulp, use_sc8 ? radio_convert_iq8 : bladerf_convert_iq16,
                            &radio->stop_requested, radio->debug_enabled) != 0)
            break;

        iters++;
        if (radio->debug_enabled && (iters % 500u) == 0u)
            fprintf(stderr,
                    "[bladerf] blocks=%lu samples_received=%llu\n",
                    iters, (unsigned long long)radio->samples_received);
    }

    free(buf);
    return NULL;
}

#define BLADERF_VERSION_FMT "%u.%u.%u"
#define BLADERF_VERSION_ARGS(v) \
    (unsigned)(v).major, (unsigned)(v).minor, (unsigned)(v).patch

/* True when @p v is at least major.minor. */
static bool bladerf_version_at_least(const struct bladerf_version *v,
                                     unsigned int major, unsigned int minor)
{
    return v->major > major || (v->major == major && v->minor >= minor);
}

static void bladerf_print_versions(const struct bladerf_version *lib,
                                   const struct bladerf_version *fw,
                                   const struct bladerf_version *fpga)
{
    fprintf(stderr,
            "[bladerf] versions: lib " BLADERF_VERSION_FMT
            ", fw " BLADERF_VERSION_FMT ", fpga " BLADERF_VERSION_FMT "\n",
            BLADERF_VERSION_ARGS(*lib), BLADERF_VERSION_ARGS(*fw),
            BLADERF_VERSION_ARGS(*fpga));
}

/*
 * Firmware/libbladeRF/FPGA compatibility gate. FX3 firmware v2.6.0 switched
 * the FX3<->FPGA streaming interface to 4x-larger GPIF buffers (2048
 * samples/message, up from 512), which requires libbladeRF >= 2.6.0 and
 * FPGA >= 0.16.0 on the host side. Upstream handles every mismatch EXCEPT
 * one by falling back to legacy 512-sample framing (new lib adapts to old
 * firmware; old lib still frames correctly while the FPGA stays < 0.16).
 * The single un-adaptable combo is old lib + new FW + new FPGA: the old
 * host stack silently mis-frames the stream and delivers 4x the configured
 * sample rate (DSP saturates every core, drops nearly every block, decodes
 * nothing). Fail fast only there; warn and continue everywhere else so
 * users can still open the device to reflash it.
 * @return 0 to continue, BLADERF_ERR_UPDATE_FW for the broken combo.
 */
static int bladerf_check_versions(struct bladerf *dev, int debug_enabled)
{
    struct bladerf_version lib, fw, fpga;

    memset(&lib, 0, sizeof(lib));
    memset(&fw, 0, sizeof(fw));
    memset(&fpga, 0, sizeof(fpga));
    bladerf_version(&lib);

    if (bladerf_fw_version(dev, &fw) != 0 || !bladerf_version_at_least(&fw, 2u, 6u))
    {
        /* Older firmware: legacy framing everywhere. Best-effort version
         * line; the FPGA query fails when no image is loaded (stays 0.0.0). */
        if (debug_enabled)
        {
            (void)bladerf_fpga_version(dev, &fpga);
            bladerf_print_versions(&lib, &fw, &fpga);
        }
        return 0;
    }

    const bool lib_ok = bladerf_version_at_least(&lib, 2u, 6u);
    const bool fpga_known = bladerf_fpga_version(dev, &fpga) == 0;
    const bool fpga_loaded = fpga_known && bladerf_is_fpga_configured(dev) == 1 &&
                             (fpga.major != 0u || fpga.minor != 0u || fpga.patch != 0u);
    const bool fpga_ok = !fpga_loaded || bladerf_version_at_least(&fpga, 0u, 16u);
    /* New FPGA means the 2048-sample framing is actually on the wire; an
     * old lib cannot parse it. Old/absent FPGA means legacy 512-sample
     * framing, which the old lib still reads. */
    const bool fpga_new = fpga_loaded && fpga_ok;

    bladerf_print_versions(&lib, &fw, &fpga);
    if (!lib_ok && fpga_new)
    {
        fprintf(stderr,
                "[bladerf] FX3 firmware " BLADERF_VERSION_FMT " with FPGA "
                BLADERF_VERSION_FMT " uses 2048-sample framing, which requires "
                "libbladeRF >= 2.6.0, but have libbladeRF " BLADERF_VERSION_FMT ".\n",
                BLADERF_VERSION_ARGS(fw), BLADERF_VERSION_ARGS(fpga),
                BLADERF_VERSION_ARGS(lib));
        fprintf(stderr,
                "[bladerf] With this mismatch the device streams at "
                "4x the configured sample rate (all cores saturated, "
                "no packets decoded). Upgrade libbladeRF (see "
                "packaging/build-bladerf-linux.sh) and retry.\n");
        return BLADERF_ERR_UPDATE_FW;
    }
    if (!lib_ok)
    {
        /* Old lib, but legacy framing is on the wire (old or not yet
         * loaded FPGA): streaming works. Warn anyway, since loading an
         * FPGA >= 0.16.0 under this lib breaks. */
        fprintf(stderr,
                "[bladerf] WARNING: FX3 firmware " BLADERF_VERSION_FMT " with "
                "libbladeRF " BLADERF_VERSION_FMT ". Legacy framing is in use, so "
                "this works, but loading an FPGA >= 0.16.0 requires "
                "libbladeRF >= 2.6.0 -- upgrade before reflashing "
                "(see https://www.nuand.com/fpga_images/).\n",
                BLADERF_VERSION_ARGS(fw), BLADERF_VERSION_ARGS(lib));
    }
    else if (!fpga_ok)
    {
        /* New lib, old FPGA: upstream falls back to the legacy message size
         * and streams fine, at reduced throughput. Nudge the upgrade
         * without blocking the reflash path. */
        fprintf(stderr,
                "[bladerf] WARNING: FPGA " BLADERF_VERSION_FMT " predates 0.16.0; "
                "using legacy message size at reduced throughput. "
                "Load a current FPGA image "
                "(see https://www.nuand.com/fpga_images/).\n",
                BLADERF_VERSION_ARGS(fpga));
    }
    return 0;
}

int bladerf_radio_open(void **out_device,
                       const char *device_id,
                       sample_dispatcher_t *dispatcher,
                       int debug_enabled)
{
    bladerf_radio_t *radio = NULL;
    int status;

    if (!out_device || !dispatcher)
        return BLADERF_ERR_INVAL;

    *out_device = NULL;
    radio = (bladerf_radio_t *)calloc(1, sizeof(*radio));
    if (!radio)
        return BLADERF_ERR_MEM;

    radio->dispatcher = dispatcher;
    radio->debug_enabled = debug_enabled;
    atomic_store_explicit(&radio->stop_requested, 0u, memory_order_release);

    if (device_id && device_id[0] != '\0')
    {
        /* Open by serial: the identifier is "<serial>" as reported by
         * bladerf_list_devices(). The backend string "*:serial=<id>"
         * selects it without walking indices. */
        char selector[BLADERF_ID_LEN + 16u];
        snprintf(selector, sizeof(selector), "*:serial=%s", device_id);
        status = bladerf_open(&radio->device, selector);
    }
    else
    {
        status = bladerf_open(&radio->device, NULL);
    }
    if (status != 0)
    {
        free(radio);
        return status;
    }

    status = bladerf_check_versions(radio->device, radio->debug_enabled);
    if (status != 0)
    {
        bladerf_close(radio->device);
        free(radio);
        return status;
    }

    /* Manual gain control: -g sets the overall gain directly (see
     * bladerf_radio_configure). AGC modes are intentionally left off so
     * captures are reproducible for decoding. */
    status = bladerf_set_gain_mode(radio->device, BLADERF_CHANNEL_RX(0),
                                   BLADERF_GAIN_MGC);
    if (status != 0 && status != BLADERF_ERR_UNSUPPORTED)
    {
        fprintf(stderr, "[bladerf] cannot set MGC mode: %s\n",
                bladerf_strerror(status));
        bladerf_close(radio->device);
        free(radio);
        return status;
    }

    *out_device = radio;
    return 0;
}

int bladerf_radio_configure(void *device, const radio_stream_config_t *config)
{
    bladerf_radio_t *radio = (bladerf_radio_t *)device;
    bladerf_channel ch = BLADERF_CHANNEL_RX(0);
    bladerf_sample_rate actual_rate = 0u;
    bladerf_bandwidth actual_bw = 0u;
    int status;
    /* Autoswitch: rates above the SC16 ceiling (i.e. the 80 Msps
     * full-band capture) use 8-bit SC8_Q7 + the oversample feature at
     * half the bit depth. Everything at or below 61.44 Msps stays in
     * 16-bit SC16_Q11 for full fidelity. No flag; the requested rate
     * alone selects the path. */
    int want_sc8 = 0;

    if (!radio || !radio->device || !config)
        return BLADERF_ERR_INVAL;

    want_sc8 = (config->sample_rate > BLADERF_SC16_MAX_SAMPLE_RATE_HZ) ? 1 : 0;

    /* The oversample feature must be set BEFORE bladerf_set_sample_rate
     * (it switches the AD9361 into overclock + selects the valid rate
     * range). Set explicitly both ways so a previous high-rate tune
     * cannot leak into a later narrow capture (and vice versa). */
    status = bladerf_enable_feature(radio->device,
                                    BLADERF_FEATURE_OVERSAMPLE,
                                    want_sc8 ? true : false);
    if (status != 0)
    {
        fprintf(stderr, "[bladerf] enable oversample=%d failed: %s\n",
                want_sc8, bladerf_strerror(status));
        return status;
    }

    status = bladerf_set_frequency(radio->device, ch, config->lo_freq_hz);
    if (status != 0)
    {
        fprintf(stderr, "[bladerf] set_frequency %llu failed: %s\n",
                (unsigned long long)config->lo_freq_hz,
                bladerf_strerror(status));
        return status;
    }

    status = bladerf_set_sample_rate(radio->device, ch, config->sample_rate,
                                     &actual_rate);
    if (status != 0)
    {
        fprintf(stderr, "[bladerf] set_sample_rate %u failed: %s\n",
                config->sample_rate, bladerf_strerror(status));
        if (want_sc8)
            fprintf(stderr,
                    "[bladerf] 8-bit rates above %u need FW >= 2.4.0 and "
                    "FPGA >= 0.15.0 with the oversample feature "
                    "(see https://www.nuand.com/fpga_images/).\n",
                    BLADERF_SC16_MAX_SAMPLE_RATE_HZ);
        return status;
    }
    if (actual_rate != config->sample_rate && radio->debug_enabled)
        fprintf(stderr, "[bladerf] sample rate %u -> actual %u\n",
                config->sample_rate, actual_rate);

    /* LPF at the sample rate keeps aliases out of the window; the part
     * snaps to its discrete options and reports back via actual_bw. */
    {
        bladerf_bandwidth want_bw = config->sample_rate;
        if (want_bw > 56000000u)
            want_bw = 56000000u;
        status = bladerf_set_bandwidth(radio->device, ch, want_bw,
                                       &actual_bw);
        if (status != 0)
        {
            fprintf(stderr, "[bladerf] set_bandwidth %u failed: %s\n",
                    want_bw, bladerf_strerror(status));
            return status;
        }
        if (radio->debug_enabled)
            fprintf(stderr, "[bladerf] bandwidth %u -> actual %u\n",
                    want_bw, actual_bw);
    }

    status = bladerf_set_gain(radio->device, ch, config->gain.bladerf_gain_db);
    if (status != 0)
    {
        fprintf(stderr, "[bladerf] set_gain %d failed: %s\n",
                config->gain.bladerf_gain_db,
                bladerf_strerror(status));
        return status;
    }

    radio->use_sc8 = want_sc8;
    if (radio->debug_enabled)
        fprintf(stderr, "[bladerf] tune lo=%llu rate=%u (%s, oversample %s)\n",
                (unsigned long long)config->lo_freq_hz,
                actual_rate != 0u ? (unsigned)actual_rate : config->sample_rate,
                radio->use_sc8 ? "SC8_Q7 8-bit" : "SC16_Q11 16-bit",
                radio->use_sc8 ? "on" : "off");
    return 0;
}

int bladerf_radio_start_rx(void *device)
{
    bladerf_radio_t *radio = (bladerf_radio_t *)device;
    int status;

    if (!radio || !radio->device || !radio->dispatcher)
        return BLADERF_ERR_INVAL;
    if (radio->thread_running)
        return BLADERF_ERR_INVAL;

    status = bladerf_sync_config(radio->device, BLADERF_RX_X1,
                                 radio->use_sc8 ? BLADERF_FORMAT_SC8_Q7
                                                : BLADERF_FORMAT_SC16_Q11,
                                 BLADERF_NUM_BUFFERS, BLADERF_BUFFER_SIZE,
                                 BLADERF_NUM_TRANSFERS,
                                 BLADERF_STREAM_TIMEOUT_MS);
    if (status != 0)
    {
        fprintf(stderr, "[bladerf] sync_config failed: %s\n",
                bladerf_strerror(status));
        return status;
    }

    status = bladerf_enable_module(radio->device, BLADERF_CHANNEL_RX(0),
                                   true);
    if (status != 0)
    {
        fprintf(stderr, "[bladerf] enable RX failed: %s\n",
                bladerf_strerror(status));
        return status;
    }

    radio->samples_received = 0ULL;
    atomic_store_explicit(&radio->stop_requested, 0u, memory_order_release);
    if (pthread_create(&radio->thread, NULL, bladerf_rx_thread, radio) != 0)
    {
        bladerf_enable_module(radio->device, BLADERF_CHANNEL_RX(0), false);
        return BLADERF_ERR_IO;
    }
    radio->thread_running = 1;
    return 0;
}

int bladerf_radio_stop_rx(void *device)
{
    bladerf_radio_t *radio = (bladerf_radio_t *)device;

    if (!radio)
        return BLADERF_ERR_INVAL;
    atomic_store_explicit(&radio->stop_requested, 1u, memory_order_release);
    if (radio->thread_running)
    {
        pthread_join(radio->thread, NULL);
        radio->thread_running = 0;
    }
    if (radio->device)
        bladerf_enable_module(radio->device, BLADERF_CHANNEL_RX(0), false);
    return 0;
}

void bladerf_radio_close(void *device)
{
    bladerf_radio_t *radio = (bladerf_radio_t *)device;
    if (!radio)
        return;

    bladerf_radio_stop_rx(radio);
    if (radio->device)
        bladerf_close(radio->device);
    free(radio);
}

int bladerf_list_devices(char ***out_identifiers, size_t *out_count)
{
    *out_identifiers = NULL;
    *out_count = 0u;

    struct bladerf_devinfo *devs = NULL;
    int n = bladerf_get_device_list(&devs);
    /* libbladeRF reports "no boards attached" as BLADERF_ERR_NODEV rather
     * than an empty list; that is a successful listing of zero devices. */
    if (n == BLADERF_ERR_NODEV)
        return 0;
    if (n < 0)
        return n;

    radio_id_list_t ids = { 0 };
    for (int i = 0; i < n; i++)
    {
        /* Serial is the stable per-board id (32 hex chars on bladeRF 2.0).
         * Skip entries with an empty serial; they cannot be reopened by
         * the "*:serial=" selector used in bladerf_radio_open(). */
        if (devs[i].serial[0] == '\0')
            continue;
        if (radio_id_list_push(&ids, devs[i].serial) != 0)
        {
            radio_id_list_discard(&ids);
            bladerf_free_device_list(devs);
            return BLADERF_ERR_MEM;
        }
    }
    bladerf_free_device_list(devs);
    radio_id_list_take(&ids, out_identifiers, out_count);
    return 0;
}

/* The 8-bit oversample path reaches 122.88 Msps on the part, but the
 * channelizer stages at most RADIO_MAX_SAMPLE_RATE_HZ, so that wins. */
const radio_backend_ops_t bladerf_backend_ops = {
    .name         = "bladerf",
    .live         = true,
    .max_rate_hz  = RADIO_MAX_SAMPLE_RATE_HZ,
    .not_found    = BLADERF_ERR_NODEV,
    .open         = bladerf_radio_open,
    .configure    = bladerf_radio_configure,
    .start_rx     = bladerf_radio_start_rx,
    .stop_rx      = bladerf_radio_stop_rx,
    .close        = bladerf_radio_close,
    .list_devices = bladerf_list_devices,
};

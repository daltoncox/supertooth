#define _GNU_SOURCE
#include "birriasdr.h"

#include "birria_stream.h"
#include "birria_sysfs.h"
#include "flag_util.h"
#include "priv_helper.h"
#include "radio_backend.h"
#include "radio_helper_proto.h"

#include <birriasdr.h>

#include <errno.h>
#include <limits.h>
#include <pthread.h>
#include <stdatomic.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>

/* Transfers of 16384 complex samples (64 KiB) x the library's default 64 in
 * flight: the configuration validated gap-free at 80 Msps for 60 s with the
 * 240 KiB device-side aggregation. Callbacks are restaged into full
 * SAMPLE_BLOCK_RADIO_CHUNK_SAMPLES blocks for the dispatcher. Larger
 * transfers do not help (the device fills one aggregate at a time) and
 * 64 x 256 KiB hits Linux's default 16 MiB usbfs limit. */
#define BIRRIA_TRANSFER_SAMPLES 16384u
#define BIRRIA_TRANSFER_COUNT 0u          /* library default (64) */
/* Restarts allowed after faults that are not clean overruns (clean ones are
 * free); past that, read_async fails and the session reports it. */
#define BIRRIA_MAX_RESTARTS 8u

#define BIRRIA_HELPER_HELLO_MS 180000     /* pkexec may wait for a password */
#define BIRRIA_TAKEOVER_REPLY_MS 30000
#define BIRRIA_RELEASE_REPLY_MS 20000

typedef struct
{
    birriasdr_dev_t *dev;
    sample_dispatcher_t *dispatcher;
    int debug_enabled;
    char port[BIRRIA_PORT_MAX + 8u];

    /* Takeover helper (Linux), alive for the whole session. */
    pid_t helper_pid;
    int helper_sock;
    int helper_holds;          /* it unbound drivers we must hand back */

    uint32_t rate_hz;
    uint64_t samples_received;
    pthread_t thread;
    int thread_running;
    _Atomic unsigned int stop_requested;
    _Atomic unsigned int failed;   /* the stream ended on its own */
    int read_result;

    /* Restaging into full RF blocks (RX thread only). */
    int16_t *stage;
    uint32_t staged;

    /* Device gaps (RX thread; the count is read after stop). */
    _Atomic uint64_t gaps;
    int gap_pending;
    int gap_overrun;           /* the pending gap is a local source overrun */
    uint64_t last_data_ns;
    unsigned long callbacks;
} birria_radio_t;

static void hand_back(birria_radio_t *radio);

static uint64_t mono_ns(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000000000ull + (uint64_t)ts.tv_nsec;
}

/* The id a listed device is known by. */
static void device_id_for(const struct birriasdr_device_info *info,
                          char *out, size_t len)
{
#if defined(__linux__)
    if (birria_port_for_busdev(NULL, info->bus, info->address, out, len) == 0)
        return;
#endif
    snprintf(out, len, "usb%u.%u", (unsigned)info->bus, (unsigned)info->address);
}

/* Index of the receiver with id @p id (NULL/"" = the first), its id in
 * @p out_id. 0, or a negative birriasdr error. */
static int find_device(const char *id, uint32_t *out_index,
                       char *out_id, size_t out_len)
{
    int n = birriasdr_get_device_count();
    if (n < 0)
        return n;
    for (int i = 0; i < n; i++)
    {
        struct birriasdr_device_info info;
        if (birriasdr_get_device_info((uint32_t)i, &info) != 0 ||
            !(info.capabilities & BIRRIASDR_CAP_RX))
            continue;
        char this_id[BIRRIA_PORT_MAX + 8u];
        device_id_for(&info, this_id, sizeof(this_id));
        if (!id || !id[0] || strcmp(id, this_id) == 0)
        {
            *out_index = (uint32_t)i;
            snprintf(out_id, out_len, "%s", this_id);
            return 0;
        }
    }
    return BIRRIASDR_ERROR_NO_DEVICE;
}

/* ---- takeover helper ------------------------------------------------- */

#if defined(__linux__)

static void helper_stop(birria_radio_t *radio)
{
    if (radio->helper_sock >= 0)
    {
        close(radio->helper_sock);   /* EOF: the helper releases and exits */
        radio->helper_sock = -1;
    }
    /* It runs as root, so it cannot be signalled: give it time to rebind. */
    priv_helper_reap(&radio->helper_pid, 15000);
}

/* One request/response; 0 or -1 (message in @p why). */
static int helper_call(birria_radio_t *radio, uint32_t op, int timeout_ms,
                       radio_helper_resp_t *resp, char *why, size_t why_len)
{
    radio_helper_req_t req = {.magic = RADIO_HELPER_MAGIC, .op = op};
    memset(resp, 0, sizeof(*resp));
    if (priv_helper_send_full(radio->helper_sock, &req, sizeof(req)) != 0 ||
        priv_helper_read_full(radio->helper_sock, resp, sizeof(*resp),
                              timeout_ms, NULL, NULL, 0) != 0 ||
        resp->magic != RADIO_HELPER_MAGIC)
    {
        snprintf(why, why_len, "%s stopped responding", RADIO_HELPER_NAME);
        return -1;
    }
    resp->msg[sizeof(resp->msg) - 1u] = '\0';
    if (resp->status != 0)
    {
        snprintf(why, why_len, "%s", resp->msg);
        return -1;
    }
    return 0;
}

/* Free the dongle from its kernel drivers. 0, or -1 with the error set. */
static int take_over(birria_radio_t *radio, const char *drivers)
{
    char helper[PATH_MAX];
    if (priv_helper_find(RADIO_HELPER_NAME, "SUPERTOOTH_RADIO_HELPER",
                         "radio_helper", helper, sizeof(helper)) != 0)
    {
        radio_set_last_error(
            "[birria] %s is in use by %s, and %s is not installed; "
            "unbind it by hand or install supertooth's radio helper",
            radio->port, drivers, RADIO_HELPER_NAME);
        return -1;
    }
    char port_arg[BIRRIA_PORT_MAX + 8u];
    snprintf(port_arg, sizeof(port_arg), "%s", radio->port);
    char pkexec[64];
    char *direct[] = {helper, port_arg, NULL};
    char *elevated[] = {pkexec, helper, port_arg, NULL};
    char **argv = direct;
    if (geteuid() != 0)
    {
        if (priv_helper_find_in_path("pkexec", pkexec, sizeof(pkexec)) != 0)
        {
            radio_set_last_error(
                "[birria] %s is in use by %s; taking it over needs root and "
                "pkexec (polkit) is not installed", radio->port, drivers);
            return -1;
        }
        argv = elevated;
    }

    fprintf(stderr, "[birria] taking over the MT7921 dongle on USB %s "
            "(%s paused until the session ends)\n", radio->port, drivers);
    radio_helper_hello_t hello;
    int rc = priv_helper_spawn(argv, &hello, sizeof(hello), RADIO_HELPER_MAGIC,
                               BIRRIA_HELPER_HELLO_MS, &radio->helper_pid,
                               &radio->helper_sock);
    if (rc != 0)
    {
        radio_set_last_error(
            "[birria] could not start %s%s (%s)%s", RADIO_HELPER_NAME,
            argv == elevated ? " via pkexec" : "",
            rc < 0 ? "authorisation refused or helper failed" : strerror(rc),
            argv == elevated ? "; members of the supertooth group need no "
                               "password (sudo usermod -aG supertooth $USER)"
                             : "");
        return -1;
    }
    if (hello.status != 0)
    {
        hello.msg[sizeof(hello.msg) - 1u] = '\0';
        radio_set_last_error("[birria] %s: %s", RADIO_HELPER_NAME, hello.msg);
        helper_stop(radio);
        return -1;
    }

    radio_helper_resp_t resp;
    char why[224];
    radio->helper_holds = 1;   /* a partial takeover is released too */
    if (helper_call(radio, RADIO_HELPER_OP_TAKEOVER, BIRRIA_TAKEOVER_REPLY_MS,
                    &resp, why, sizeof(why)) != 0)
    {
        radio_set_last_error("[birria] takeover of %s failed: %s", radio->port, why);
        return -1;
    }
    if (radio->debug_enabled)
        fprintf(stderr, "[birria] unbound %s from %u interface(s)\n",
                resp.msg, resp.count);
    return 0;
}

/* Hand the dongle back to its drivers (no-op without a helper). */
static void hand_back(birria_radio_t *radio)
{
    if (radio->helper_sock < 0)
        return;
    if (radio->helper_holds)
    {
        radio_helper_resp_t resp;
        char why[224];
        if (helper_call(radio, RADIO_HELPER_OP_RELEASE, BIRRIA_RELEASE_REPLY_MS,
                        &resp, why, sizeof(why)) != 0)
            fprintf(stderr, "[birria] could not restore %s as a Wi-Fi/Bluetooth "
                    "card: %s (recover with: sudo %s --release %s)\n",
                    radio->port, why, RADIO_HELPER_NAME, radio->port);
        else
            fprintf(stderr, "[birria] %s handed back to %s\n", radio->port,
                    resp.msg[0] ? resp.msg : "its drivers");
        radio->helper_holds = 0;
    }
    helper_stop(radio);
}

#else /* !__linux__: no in-box driver claims the dongle */

static int take_over(birria_radio_t *radio, const char *drivers)
{
    radio_set_last_error("[birria] %s is in use by %s", radio->port, drivers);
    return -1;
}

static void hand_back(birria_radio_t *radio)
{
    (void)radio;
}

#endif

static const char *open_hint(int status)
{
    switch (status)
    {
    case BIRRIASDR_ERROR_ACCESS:
        return " (no USB permission: install supertooth's udev rule "
               "60-supertooth-birria.rules and join the plugdev group)";
    case BIRRIASDR_ERROR_BUSY:
        return " (another program, or a kernel driver, holds the Wi-Fi interface)";
    case BIRRIASDR_ERROR_COLD_BOOT:
        return " (unplug and replug the dongle)";
    default:
        return "";
    }
}

/* ---- stream ----------------------------------------------------------- */

/* Push the staged samples (a full block, or the partial one before a gap). */
static void flush_stage(birria_radio_t *radio)
{
    if (radio->staged == 0u)
        return;
    radio_push_live(radio->dispatcher, &radio->samples_received, radio->stage,
                    radio->staged, birria_convert_iq14, &radio->stop_requested,
                    radio->debug_enabled);
    radio->staged = 0u;
}

/* Library recovery: a local source gap (the capture ring overran; the
 * firmware restarts the capture in place) or a full acquisition restart. The
 * library does not say how many samples were lost: on_samples() works it out. */
static void on_gap(const struct birriasdr_recovery_event *event, void *context)
{
    birria_radio_t *radio = (birria_radio_t *)context;
    flush_stage(radio);
    radio->gap_pending = 1;
    radio->gap_overrun = event->error == BIRRIASDR_ERROR_OVERRUN &&
        event->previous.firmware_state == BIRRIA_FW_SOURCE_OVERRUN;
    uint64_t n = atomic_fetch_add(&radio->gaps, 1u) + 1u;
    if (radio->debug_enabled && (n <= 10u || (n % 100u) == 0u))
        fprintf(stderr, "[birria] gap #%llu: %s (firmware state %u)\n",
                (unsigned long long)n, birriasdr_strerror(event->error),
                (unsigned)event->previous.firmware_state);
}

static void on_samples(const int16_t *iq, uint32_t count, uint64_t first_sample,
                       void *context)
{
    birria_radio_t *radio = (birria_radio_t *)context;
    (void)first_sample;   /* a delivered count, not RF time: see on_gap */
    if (flag_is_set(&radio->stop_requested))
    {
        birriasdr_cancel_async(radio->dev);
        return;
    }
    uint64_t now = mono_ns();
    if (radio->gap_pending)
    {
        /* Wall time is right for a full restart (callbacks resume tens of ms
         * later, after the host queue was torn down) but not for a local
         * overrun: the queued post-gap data arrives ~0.2 ms after the last
         * pre-gap callback, while the firmware threw away a fixed ~0.77 ms
         * backlog. Missing that shifted every tracked piconet by 1.23 slots
         * per gap. Take the larger, so a restart reported as an overrun
         * still advances by its real duration. */
        uint64_t skip = radio->last_data_ns
            ? birria_gap_advance(now - radio->last_data_ns, radio->rate_hz, count)
            : 0u;
        if (radio->gap_overrun)
        {
            uint64_t loss = birria_overrun_loss(radio->rate_hz);
            if (loss > skip)
                skip = loss;
        }
        radio->samples_received += skip;
        radio->gap_pending = 0;
        radio->gap_overrun = 0;
    }
    radio->callbacks++;

    while (count > 0u)
    {
        uint32_t room = SAMPLE_BLOCK_RADIO_CHUNK_SAMPLES - radio->staged;
        uint32_t n = count < room ? count : room;
        memcpy(radio->stage + 2u * radio->staged, iq, (size_t)n * 2u * sizeof(int16_t));
        radio->staged += n;
        iq += 2u * n;
        count -= n;
        if (radio->staged == SAMPLE_BLOCK_RADIO_CHUNK_SAMPLES)
            flush_stage(radio);
    }
    radio->last_data_ns = mono_ns();
}

static void *rx_thread(void *arg)
{
    birria_radio_t *radio = (birria_radio_t *)arg;
    int status = birriasdr_read_async(radio->dev, on_samples, radio,
                                      BIRRIA_TRANSFER_COUNT,
                                      BIRRIA_TRANSFER_SAMPLES);
    radio->read_result = status;
    if (!flag_is_set(&radio->stop_requested))
    {
        struct birriasdr_stream_stats st;
        memset(&st, 0, sizeof(st));
        birriasdr_get_stream_stats(radio->dev, &st);
        /* The acquisition refuses to start when the chip still holds forced
         * analog gain from a capture that never shut down (the process was
         * killed or crashed): only a power cycle clears it. */
        const char *hint = open_hint(status);
        if (status == BIRRIASDR_ERROR_STATE && st.stage == BIRRIASDR_STAGE_GAIN &&
            st.samples == 0u)
            hint = " (the dongle still holds gain overrides from a capture that "
                   "did not shut down cleanly, e.g. a killed session: unplug and "
                   "replug it)";
        radio_set_last_error("[birria] stream ended: %s%s (stage %d, firmware "
                             "state %u, %llu samples)",
                             status ? birriasdr_strerror(status) : "device stopped",
                             hint, (int)st.stage, (unsigned)st.firmware_state,
                             (unsigned long long)st.samples);
        atomic_store(&radio->failed, 1u);
    }
    if (radio->debug_enabled)
        fprintf(stderr, "[birria] callbacks=%lu samples_received=%llu gaps=%llu\n",
                radio->callbacks, (unsigned long long)radio->samples_received,
                (unsigned long long)atomic_load(&radio->gaps));
    return NULL;
}

/* ---- backend ops ------------------------------------------------------ */

/* libbirriasdr locks a device with a 0600 file in /tmp. One left by a run
 * as another user (root vs. you) cannot be opened (fs.protected_regular),
 * which the library reports as ACCESS: say so instead of blaming USB
 * permissions. Writes the explanation into @p out, or "" if not that. */
static void stale_lock_hint(uint32_t index, char *out, size_t len)
{
    out[0] = '\0';
    struct birriasdr_device_info info;
    if (birriasdr_get_device_info(index, &info) != 0)
        return;
    char path[96];
    if (info.vid == 0x3574u && info.pid == 0x6211u)
        snprintf(path, sizeof(path), "/tmp/sdr-wifi-3574-6211.lock");
    else
        snprintf(path, sizeof(path), "/tmp/birriasdr-%u-%u.lock",
                 (unsigned)info.bus, (unsigned)info.address);
    struct stat st;
    if (lstat(path, &st) == 0 && st.st_uid != geteuid())
        snprintf(out, len, " (the device lock %s belongs to another user, left "
                 "by a run as a different user; remove it: sudo rm %s)", path, path);
}

int birriasdr_radio_open(void **out_device, const char *device_id,
                         sample_dispatcher_t *dispatcher, int debug_enabled)
{
    if (!out_device || !dispatcher)
        return BIRRIASDR_ERROR_INVALID;
    *out_device = NULL;

    birria_radio_t *radio = (birria_radio_t *)calloc(1, sizeof(*radio));
    if (!radio)
        return BIRRIASDR_ERROR_NO_MEMORY;
    radio->dispatcher = dispatcher;
    radio->debug_enabled = debug_enabled;
    radio->helper_sock = -1;
    atomic_store(&radio->stop_requested, 0u);
    atomic_store(&radio->gaps, 0u);

    uint32_t index = 0u;
    int status = find_device(device_id, &index, radio->port, sizeof(radio->port));
    if (status != 0)
    {
        if (device_id && device_id[0])
            radio_set_last_error("[birria] no BirriaSDR dongle at %s", device_id);
        free(radio);
        return BIRRIASDR_ERROR_NO_DEVICE;
    }

#if defined(__linux__)
    birria_binding_t bound[BIRRIA_MAX_BINDINGS];
    int nbound = birria_port_bindings(NULL, radio->port, bound, BIRRIA_MAX_BINDINGS);
    if (nbound > 0)
    {
        char drivers[96] = "";
        size_t used = 0u;
        for (int i = 0; i < nbound && i < (int)BIRRIA_MAX_BINDINGS; i++)
        {
            if (strstr(drivers, bound[i].driver))
                continue;
            int w = snprintf(drivers + used, sizeof(drivers) - used, "%s%s",
                             used ? "/" : "", bound[i].driver);
            if (w > 0 && (size_t)w < sizeof(drivers) - used)
                used += (size_t)w;
        }
        if (take_over(radio, drivers) != 0)
        {
            hand_back(radio);
            free(radio);
            return BIRRIASDR_ERROR_BUSY;
        }
    }
#endif

    /* Startup may reset the USB device, which invalidates the handle
     * (NO_DEVICE): re-enumerate and try once more. */
    for (int attempt = 0; attempt < 2; attempt++)
    {
        char id[BIRRIA_PORT_MAX + 8u];
        status = find_device(radio->port, &index, id, sizeof(id));
        if (status == 0)
            status = birriasdr_open(&radio->dev, index);
        if (status != BIRRIASDR_ERROR_NO_DEVICE)
            break;
        struct timespec ts = {0, 500 * 1000 * 1000};
        nanosleep(&ts, NULL);
    }
    if (status == 0)
        status = birriasdr_set_recovery(radio->dev, BIRRIA_MAX_RESTARTS,
                                        on_gap, radio);
    if (status != 0)
    {
        char lock_hint[320] = "";
        if (status == BIRRIASDR_ERROR_ACCESS)
            stale_lock_hint(index, lock_hint, sizeof(lock_hint));
        radio_set_last_error("[birria] cannot open %s: %s%s", radio->port,
                             birriasdr_strerror(status),
                             lock_hint[0] ? lock_hint : open_hint(status));
        birriasdr_radio_close(radio);
        return status == BIRRIASDR_ERROR_NO_DEVICE ? BIRRIASDR_ERROR_IO : status;
    }
    *out_device = radio;
    return 0;
}

int birriasdr_radio_configure(void *device, const radio_stream_config_t *config)
{
    birria_radio_t *radio = (birria_radio_t *)device;
    if (!radio || !radio->dev || !config)
        return BIRRIASDR_ERROR_INVALID;
    if (!birria_rate_supported(config->sample_rate))
    {
        radio_set_last_error("[birria] %u sps is not a BirriaSDR rate "
                             "(10, 20, 40 or 80 Msps)", config->sample_rate);
        return BIRRIASDR_ERROR_UNSUPPORTED;
    }

    radio_gain_spec_t gain = config->gain;
    if (!gain.present)
        radio_gain_default(&gain);
    struct birriasdr_gain codes = {
        .lna = (uint8_t)gain.birria_lna,
        .lpf = (uint8_t)gain.birria_lpf,
        .digital = (uint8_t)gain.birria_dig,
    };

    int status = birriasdr_set_center_freq(radio->dev, config->lo_freq_hz);
    const char *what = "center frequency";
    if (status == 0)
    {
        what = "sample rate";
        status = birriasdr_set_sample_rate(radio->dev, config->sample_rate);
    }
    if (status == 0)
    {
        what = "manual gain mode";
        status = birriasdr_set_tuner_gain_mode(radio->dev, 1);
    }
    if (status == 0)
    {
        what = "gain codes";
        status = birriasdr_set_gain_codes(radio->dev, &codes);
    }
    if (status != 0)
    {
        radio_set_last_error("[birria] cannot set %s: %s", what,
                             birriasdr_strerror(status));
        return status;
    }
    radio->rate_hz = config->sample_rate;
    if (radio->debug_enabled)
        fprintf(stderr, "[birria] %s: LO %llu Hz, %u sps, gain %d,%d,%d (lib %s)\n",
                radio->port, (unsigned long long)config->lo_freq_hz,
                config->sample_rate, gain.birria_lna, gain.birria_lpf,
                gain.birria_dig, birriasdr_get_version());
    return 0;
}

int birriasdr_radio_start_rx(void *device)
{
    birria_radio_t *radio = (birria_radio_t *)device;
    if (!radio || !radio->dev || radio->rate_hz == 0u)
        return BIRRIASDR_ERROR_STATE;
    if (radio->thread_running)
        return 0;
    if (!radio->stage)
    {
        radio->stage = (int16_t *)malloc((size_t)SAMPLE_BLOCK_RADIO_CHUNK_SAMPLES *
                                         2u * sizeof(int16_t));
        if (!radio->stage)
            return BIRRIASDR_ERROR_NO_MEMORY;
    }
    radio->staged = 0u;
    radio->samples_received = 0u;
    radio->gap_pending = 0;
    radio->gap_overrun = 0;
    radio->last_data_ns = 0u;
    radio->read_result = 0;
    atomic_store(&radio->failed, 0u);
    atomic_store(&radio->stop_requested, 0u);
    if (pthread_create(&radio->thread, NULL, rx_thread, radio) != 0)
        return BIRRIASDR_ERROR_NO_MEMORY;
    radio->thread_running = 1;
    return 0;
}

int birriasdr_radio_stop_rx(void *device)
{
    birria_radio_t *radio = (birria_radio_t *)device;
    if (!radio)
        return BIRRIASDR_ERROR_INVALID;
    atomic_store(&radio->stop_requested, 1u);
    if (radio->thread_running)
    {
        birriasdr_cancel_async(radio->dev);
        pthread_join(radio->thread, NULL);
        radio->thread_running = 0;
    }
    return 0;
}

void birriasdr_radio_close(void *device)
{
    birria_radio_t *radio = (birria_radio_t *)device;
    if (!radio)
        return;
    birriasdr_radio_stop_rx(radio);
    if (radio->dev)
    {
        birriasdr_close(radio->dev);
        radio->dev = NULL;
    }
    hand_back(radio);   /* only after the handle is gone */
    free(radio->stage);
    free(radio);
}

int birriasdr_list_devices(char ***out_identifiers, size_t *out_count)
{
    *out_identifiers = NULL;
    *out_count = 0u;
    int n = birriasdr_get_device_count();
    if (n < 0)
        return n;
    radio_id_list_t ids = {0};
    for (int i = 0; i < n; i++)
    {
        struct birriasdr_device_info info;
        if (birriasdr_get_device_info((uint32_t)i, &info) != 0 ||
            !(info.capabilities & BIRRIASDR_CAP_RX))
            continue;
        char id[BIRRIA_PORT_MAX + 8u];
        device_id_for(&info, id, sizeof(id));
        if (radio_id_list_push(&ids, id) != 0)
        {
            radio_id_list_discard(&ids);
            return BIRRIASDR_ERROR_NO_MEMORY;
        }
    }
    radio_id_list_take(&ids, out_identifiers, out_count);
    return 0;
}

static bool birriasdr_is_finished(void *device)
{
    birria_radio_t *radio = (birria_radio_t *)device;
    return radio && atomic_load(&radio->failed) != 0u;
}

static uint64_t birriasdr_gap_count(void *device)
{
    birria_radio_t *radio = (birria_radio_t *)device;
    return radio ? atomic_load(&radio->gaps) : 0u;
}

const radio_backend_ops_t birriasdr_backend_ops = {
    .name           = "birria",
    .live           = true,
    .max_rate_hz    = 80000000u,
    .not_found      = BIRRIASDR_ERROR_NO_DEVICE,
    .open           = birriasdr_radio_open,
    .configure      = birriasdr_radio_configure,
    .start_rx       = birriasdr_radio_start_rx,
    .stop_rx        = birriasdr_radio_stop_rx,
    .close          = birriasdr_radio_close,
    .list_devices   = birriasdr_list_devices,
    .is_finished    = birriasdr_is_finished,
    .rate_supported = birria_rate_supported,
    .gap_count      = birriasdr_gap_count,
};

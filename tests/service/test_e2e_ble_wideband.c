/* End-to-end wideband decode regression (no RF hardware required).
 *
 * Synthesises a real 80 Msps capture: GFSK/GMSK-modulated BLE advertising
 * packets on three RF channels spread across the whole 80 MHz span (the
 * lowest, a middle and the highest channel, so they land in different parts
 * of the single wideband PFB), plus a little noise. The capture is replayed
 * losslessly through the complete session (file radio -> channelizer ->
 * channel workers -> BLE decoder -> collector). Packets are swept across
 * eight timing offsets within a symbol (the demodulator has no timing
 * recovery, so only part of the offsets decode, whatever the channelizer).
 * Every decoded packet must be intact, appear exactly once and be tagged
 * with the right channel, and a healthy fraction of the sweep must decode:
 *
 *  - BLE-only, 40 channels: 2 MHz grid, M = 40, stride-2 readers;
 *  - hybrid, BR/EDR "all" window: 1 MHz grid, M = 80, stride-1 BLE readers.
 *
 * This test uses only the public session API, so it runs unchanged against
 * any channelizer implementation behind it.
 */
#include <complex.h>
#include <math.h>
#include <pthread.h>
#include <stdatomic.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include <liquid/liquid.h>

#include "../ble/ble_test_stream.h"
#include "session.h"
#include "wav.h"

static int g_failures = 0;

#define CHECK(cond, fmt, ...)                                                 \
    do {                                                                      \
        if (!(cond)) {                                                        \
            printf("FAIL %s:%d " fmt "\n", __FILE__, __LINE__, __VA_ARGS__);  \
            g_failures++;                                                     \
        }                                                                     \
    } while (0)

#define FS_HZ 80000000u
#define LO_HZ 2441000000ull
#define SPS 80u                  /* samples per BLE symbol (1 Msym/s) */
#define SLOT_SAMPLES 20000u      /* 250 us per packet slot */
#define PKTS_PER_CHANNEL 32u
#define OFFSETS 8u               /* timing offsets swept across one symbol */
#define N_CHANNELS 3u
#define TOTAL_SLOTS (PKTS_PER_CHANNEL * N_CHANNELS + 2u)
#define ADV_PAYLOAD_LEN 9u       /* AdvA(6) + one 3-byte AD structure */

static const unsigned int g_rf[N_CHANNELS] = {0u, 12u, 39u};
static const unsigned int g_adv_ch[N_CHANNELS] = {37u, 38u, 39u};

static void make_pdu(uint8_t *pdu, unsigned int chan, unsigned int idx)
{
    pdu[0] = 0x00u; /* ADV_IND, TxAdd = 0 */
    pdu[1] = ADV_PAYLOAD_LEN;
    pdu[2] = (uint8_t)(0xA0u + chan);
    pdu[3] = (uint8_t)idx;
    pdu[4] = 0xC0u;
    pdu[5] = 0x11u;
    pdu[6] = 0x22u;
    pdu[7] = 0x33u;
    pdu[8] = 0x02u; /* AD: flags */
    pdu[9] = 0x01u;
    pdu[10] = 0x06u;
}

/* Modulate the packet's air bits (GMSK, h = 0.5, BT = 0.5) at 80 Msps into
 * out[], then shift it to offset_hz from the LO. Returns samples written. */
static size_t modulate_packet(const ble_test_stream_t *bits,
                              double offset_hz, uint64_t n0,
                              float complex *out)
{
    gmskmod mod = gmskmod_create(SPS, 3u, 0.5f);
    size_t n = 0u;
    /* Lead-in: alternating bits settle the Gaussian filter before the
     * preamble (0xAA/0x55 are alternating anyway). */
    for (unsigned int i = 0u; i < 6u; i++)
    {
        gmskmod_modulate(mod, i & 1u, &out[n]);
        n += SPS;
    }
    for (unsigned int i = 0u; i < bits->count; i++)
    {
        unsigned int b = (bits->bytes[i / 8u] >> (i % 8u)) & 1u;
        gmskmod_modulate(mod, b, &out[n]);
        n += SPS;
    }
    for (unsigned int i = 0u; i < 6u; i++) /* flush the filter tail */
    {
        gmskmod_modulate(mod, 0u, &out[n]);
        n += SPS;
    }
    gmskmod_destroy(mod);

    const double w = 2.0 * M_PI * offset_hz / (double)FS_HZ;
    for (size_t j = 0u; j < n; j++)
        out[j] *= (float)0.5 * cexpf(I * (float)fmod(w * (double)(n0 + j),
                                                     2.0 * M_PI));
    return n;
}

static int write_capture(const char *path)
{
    const size_t total = (size_t)TOTAL_SLOTS * SLOT_SAMPLES;
    float complex *buf = calloc(total, sizeof(float complex));
    float complex *pkt = malloc(SLOT_SAMPLES * sizeof(float complex));
    if (!buf || !pkt)
        return -1;

    unsigned int slot = 1u;
    for (unsigned int idx = 0u; idx < PKTS_PER_CHANNEL; idx++)
    {
        for (unsigned int c = 0u; c < N_CHANNELS; c++, slot++)
        {
            uint8_t pdu[2u + ADV_PAYLOAD_LEN];
            make_pdu(pdu, c, idx);
            ble_test_stream_t bits;
            bts_reset(&bits);
            bts_push_preamble(&bits, bts_preamble_for_aa(BLE_ADVERTISING_AA));
            bts_push_aa(&bits, (uint32_t)BLE_ADVERTISING_AA);
            bts_push_pdu(&bits, pdu, sizeof(pdu), (uint8_t)g_adv_ch[c],
                         BLE_CRC_INIT_ADV);

            double off = (double)ble_rf_channel_freq_hz(g_rf[c]) -
                         (double)LO_HZ;
            /* Sweep the packet's start across one symbol period: the
             * demodulator has no timing recovery, so decode depends on where
             * the symbol centres land relative to the 2 Msps grid. */
            size_t start = (size_t)slot * SLOT_SAMPLES + 1000u +
                           (idx % OFFSETS) * (SPS / OFFSETS);
            size_t n = modulate_packet(&bits, off, start, pkt);
            if (n + 1000u > SLOT_SAMPLES)
                return -1;
            for (size_t j = 0u; j < n; j++)
                buf[start + j] += pkt[j];
        }
    }

    /* Deterministic noise (sum of uniforms ~ gaussian), sigma ~ 0.01. */
    uint32_t lcg = 0xC0FFEEu;
    for (size_t i = 0u; i < total; i++)
    {
        float re = 0.0f, im = 0.0f;
        for (int k = 0; k < 4; k++)
        {
            lcg = lcg * 1664525u + 1013904223u;
            re += (float)(lcg >> 8) / 8388608.0f - 1.0f;
            lcg = lcg * 1664525u + 1013904223u;
            im += (float)(lcg >> 8) / 8388608.0f - 1.0f;
        }
        buf[i] += 0.005f * (re + im * I);
    }

    wav_writer_t w;
    if (wav_write_open(path, FS_HZ, WAV_SAMP_S16, LO_HZ, &w) != 0)
        return -1;
    for (size_t pos = 0u; pos < total; pos += 8192u)
    {
        size_t n = total - pos > 8192u ? 8192u : total - pos;
        if (wav_write_frames(&w, &buf[pos], n) != 0)
            return -1;
    }
    free(buf);
    free(pkt);
    return wav_write_close(&w);
}

/* ---- session callback ---------------------------------------------------- */

typedef struct
{
    pthread_mutex_t mu;
    unsigned int    seen[N_CHANNELS][PKTS_PER_CHANNEL];
    unsigned int    bad;   /* adv frames that do not match any sent packet */
    unsigned int    total;
} rx_t;

static void on_ble(const ble_event_t *ev, void *user)
{
    rx_t *rx = user;
    pthread_mutex_lock(&rx->mu);
    rx->total++;
    int matched = 0;
    if (ev->frame.kind == BLE_FRAME_ADVERTISING &&
        ev->frame.access_address == (uint32_t)BLE_ADVERTISING_AA)
    {
        for (unsigned int c = 0u; c < N_CHANNELS && !matched; c++)
        {
            if (ev->meta.center_frequency_hz !=
                ble_rf_channel_freq_hz(g_rf[c]))
                continue;
            /* raw_pdu holds the whitened air bytes (PDU + CRC). */
            uint8_t air[BLE_PDU_MAX_BYTES + BLE_CRC_BYTES];
            unsigned int nb = ev->frame.raw_pdu_bytes;
            if (nb > sizeof(air))
                nb = sizeof(air);
            memcpy(air, ev->frame.raw_pdu, nb);
            ble_dewhiten(air, nb, (uint8_t)g_adv_ch[c]);
            for (unsigned int idx = 0u; idx < PKTS_PER_CHANNEL; idx++)
            {
                uint8_t pdu[2u + ADV_PAYLOAD_LEN];
                make_pdu(pdu, c, idx);
                if (nb == sizeof(pdu) + BLE_CRC_BYTES &&
                    memcmp(air, pdu, sizeof(pdu)) == 0)
                {
                    rx->seen[c][idx]++;
                    matched = 1;
                    break;
                }
            }
        }
    }
    if (!matched)
    {
        if (getenv("E2E_VERBOSE") && rx->bad < 6u)
        {
            printf("   unmatched: kind=%d aa=%08x center=%u bytes=%u pdu:",
                   (int)ev->frame.kind, ev->frame.access_address,
                   ev->meta.center_frequency_hz, ev->frame.raw_pdu_bytes);
            for (unsigned int b = 0u; b < ev->frame.raw_pdu_bytes && b < 16u; b++)
                printf(" %02x", ev->frame.raw_pdu[b]);
            printf("\n");
        }
        rx->bad++;
    }
    pthread_mutex_unlock(&rx->mu);
}

static void run_scenario(const char *path, const char *tag, int ble_only)
{
    rx_t rx;
    memset(&rx, 0, sizeof(rx));
    pthread_mutex_init(&rx.mu, NULL);

    session_t s;
    memset(&s, 0, sizeof(s));
    session_config_t cfg = {
        .device_type = RADIO_DEVICE_FILE,
        .device_id = path,
        .debug = 0,
        .file_exhaustive = 1,
    };
#ifdef E2E_HAVE_PFB_WORKERS
    if (getenv("E2E_WORKERS"))
        cfg.pfb_workers = (unsigned int)atoi(getenv("E2E_WORKERS"));
#endif
    session_ble_config_t lcfg = {.enforce_crc = 1u};
    session_bredr_config_t bcfg = {0};
    int rc = session_init(&s, &cfg);
    CHECK(rc == 0, "%s: session_init", tag);
    if (rc != 0)
        return;
    session_enable_ble(&s, &lcfg, on_ble, &rx);
    if (ble_only)
        rc = session_tune(&s, SESSION_REF_BLE, 0u, 40u);
    else
    {
        session_enable_bredr(&s, &bcfg, NULL, NULL);
        rc = session_tune(&s, SESSION_REF_BREDR, 0u, 79u);
    }
    CHECK(rc == 0, "%s: session_tune", tag);
    CHECK(s.sample_rate_hz == FS_HZ && s.lo_frequency_hz == LO_HZ,
          "%s: tune gave %u Hz @ %u", tag, s.sample_rate_hz,
          s.lo_frequency_hz);
    if (rc == 0)
        CHECK(session_run(&s) == 0, "%s: session_run", tag);

    CHECK(session_dropped_blocks(&s) == 0ul, "%s: dropped %lu blocks", tag,
          session_dropped_blocks(&s));

    unsigned int got = 0u, by_off[OFFSETS] = {0};
    for (unsigned int c = 0u; c < N_CHANNELS; c++)
    {
        unsigned int ch_got = 0u;
        for (unsigned int i = 0u; i < PKTS_PER_CHANNEL; i++)
        {
            CHECK(rx.seen[c][i] <= 1u,
                  "%s: rf%u pkt %u decoded %u times (want <= 1)", tag,
                  g_rf[c], i, rx.seen[c][i]);
            if (rx.seen[c][i] == 1u)
            {
                ch_got++;
                by_off[i % OFFSETS]++;
            }
        }
        CHECK(ch_got * 4u >= PKTS_PER_CHANNEL,
              "%s: rf%u only %u/%u packets decoded (want >= 25%%)", tag,
              g_rf[c], ch_got, PKTS_PER_CHANNEL);
        got += ch_got;
    }
    CHECK(rx.bad == 0u, "%s: %u unexpected/garbled BLE events", tag, rx.bad);
    CHECK(got * 5u >= N_CHANNELS * PKTS_PER_CHANNEL * 2u,
          "%s: only %u/%u packets decoded (want >= 40%%)", tag, got,
          N_CHANNELS * PKTS_PER_CHANNEL);
    printf("   %s: %u/%u packets decoded; by timing offset (1/8 symbol steps):",
           tag, got, N_CHANNELS * PKTS_PER_CHANNEL);
    for (unsigned int o = 0u; o < OFFSETS; o++)
        printf(" %2u", by_off[o]);
    printf("  (of %u each)\n", N_CHANNELS * PKTS_PER_CHANNEL / OFFSETS);
    session_destroy(&s);
    pthread_mutex_destroy(&rx.mu);
}

int main(void)
{
    char path[256];
    snprintf(path, sizeof(path), "/tmp/test_e2e_ble_wideband_%d.wav",
             (int)getpid());
    if (write_capture(path) != 0)
    {
        printf("FAIL could not synthesise capture\n");
        return 1;
    }
    run_scenario(path, "ble-only 40ch (M=40, stride 2)", 1);
    run_scenario(path, "hybrid all-79 (M=80, stride 1)", 0);
    if (getenv("E2E_KEEP"))
        printf("   capture kept at %s\n", path);
    else
        unlink(path);

    if (g_failures)
    {
        printf("test_e2e_ble_wideband: %d failure(s)\n", g_failures);
        return 1;
    }
    printf("test_e2e_ble_wideband: ok\n");
    return 0;
}

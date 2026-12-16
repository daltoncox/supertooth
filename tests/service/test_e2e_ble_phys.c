/* End-to-end LE PHY regression: LE 1M, LE 2M and LE Coded (S=8, S=2) over
 * real IQ through the whole session (no RF hardware required).
 *
 * Synthesises an 80 Msps capture with ADV_IND packets on three RF channels
 * across the span (lowest, middle, highest), each PHY swept over eight
 * timing offsets within a symbol. 1M and Coded are GMSK at 1 Msym/s (Coded
 * symbols come from the independent reference transmitter in
 * tests/common/ble_coded_encode.h), 2M at 2 Msym/s with its 16-bit
 * preamble. The three channels transmit at the same time (they are apart
 * in frequency), which keeps the capture short. Replayed losslessly:
 *
 *  - BLE-only, all PHYs: 2 MHz grid at 4 Msps (stride 1); every PHY must
 *    decode, each frame intact, once, on the right channel, with its PHY;
 *  - BLE-only, --le-phy 1m: no 2M or Coded frames at all;
 *  - hybrid: 1 MHz grid; 1M and Coded read their bin, 2M a 4 Msps stream
 *    rebuilt from three adjacent bins (dsp/bin_synth.h).
 */
#include <complex.h>
#include <math.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include <liquid/liquid.h>

#include "ble_coded_encode.h"
#include "ble_test_stream.h"
#include "session.h"
#include "test_assert.h"
#include "test_util.h"

#define FS_HZ 80000000u
#define LO_HZ 2441000000ull
#define SPS_1M 80u
#define SPS_2M 40u
#define OFFSETS 8u
#define N_CHANNELS 3u
#define ADV_PAYLOAD_LEN 9u

enum { K_1M = 0, K_2M, K_S8, K_S2, N_KINDS };
static const char *k_name[N_KINDS] = {"1M", "2M", "Coded S=8", "Coded S=2"};
static const receiver_phy_t k_phy[N_KINDS] = {
    RECEIVER_PHY_LE_1M, RECEIVER_PHY_LE_2M, RECEIVER_PHY_LE_CODED_S8,
    RECEIVER_PHY_LE_CODED_S2};
static const unsigned int k_count[N_KINDS] = {16u, 16u, 16u, 16u};
static const unsigned int k_slot[N_KINDS] = {20000u, 12000u, 112000u, 52000u};

static const unsigned int g_rf[N_CHANNELS] = {0u, 12u, 39u};
static const unsigned int g_adv_ch[N_CHANNELS] = {37u, 38u, 39u};

#define MAX_PKTS 16u

static void make_pdu(uint8_t *pdu, unsigned int kind, unsigned int chan,
                     unsigned int idx)
{
    pdu[0] = 0x00u; /* ADV_IND */
    pdu[1] = ADV_PAYLOAD_LEN;
    pdu[2] = (uint8_t)(0xA0u + chan);
    pdu[3] = (uint8_t)idx;
    pdu[4] = (uint8_t)(0xB0u + kind);
    pdu[5] = 0x11u;
    pdu[6] = 0x22u;
    pdu[7] = 0x33u;
    pdu[8] = 0x02u;
    pdu[9] = 0x01u;
    pdu[10] = 0x06u;
}

/* GMSK-modulate @p nsym 0/1 symbols at @p sps, shifted to @p offset_hz,
 * added into out[] from absolute sample @p n0. */
static void add_symbols(const uint8_t *sym, unsigned int nsym, unsigned int sps,
                        double offset_hz, size_t n0, float complex *buf)
{
    gmskmod mod = gmskmod_create(sps, 3u, 0.5f);
    float complex *tmp = malloc((size_t)(nsym + 12u) * sps * sizeof(*tmp));
    size_t n = 0u;
    for (unsigned int i = 0u; i < 6u; i++, n += sps)
        gmskmod_modulate(mod, i & 1u, &tmp[n]);
    for (unsigned int i = 0u; i < nsym; i++, n += sps)
        gmskmod_modulate(mod, sym[i], &tmp[n]);
    for (unsigned int i = 0u; i < 6u; i++, n += sps)
        gmskmod_modulate(mod, 0u, &tmp[n]);
    gmskmod_destroy(mod);
    const double w = 2.0 * M_PI * offset_hz / (double)FS_HZ;
    for (size_t j = 0u; j < n; j++)
        buf[n0 + j] += 0.5f * tmp[j] *
                       cexpf(I * (float)fmod(w * (double)(n0 + j), 2.0 * M_PI));
    free(tmp);
}

/* Air symbols of packet (kind, chan, idx) into sym[]; returns the count. */
static unsigned int packet_symbols(unsigned int kind, unsigned int c,
                                   unsigned int idx, uint8_t *sym)
{
    uint8_t pdu[2u + ADV_PAYLOAD_LEN];
    make_pdu(pdu, kind, c, idx);
    if (kind == K_S8 || kind == K_S2)
    {
        static bce_stream_t cs;
        cs.n = 0u;
        bce_packet(&cs, BLE_ADVERTISING_AA, pdu, sizeof(pdu),
                   (uint8_t)g_adv_ch[c], BLE_CRC_INIT_ADV, kind == K_S8 ? 8u : 2u);
        memcpy(sym, cs.sym, cs.n);
        return cs.n;
    }
    ble_test_stream_t bits;
    bts_reset(&bits);
    if (kind == K_2M)
        bts_push_preamble(&bits, bts_preamble_for_aa(BLE_ADVERTISING_AA));
    bts_push_preamble(&bits, bts_preamble_for_aa(BLE_ADVERTISING_AA));
    bts_push_aa(&bits, (uint32_t)BLE_ADVERTISING_AA);
    bts_push_pdu(&bits, pdu, sizeof(pdu), (uint8_t)g_adv_ch[c], BLE_CRC_INIT_ADV);
    for (unsigned int i = 0u; i < bits.count; i++)
        sym[i] = (bits.bytes[i / 8u] >> (i % 8u)) & 1u;
    return bits.count;
}

static size_t g_total;

static float complex buffer_sample(size_t i, void *ctx)
{
    return ((const float complex *)ctx)[i];
}

static int write_capture(const char *path)
{
    size_t total = 20000u;
    for (unsigned int k = 0u; k < N_KINDS; k++)
        total += (size_t)k_count[k] * k_slot[k];
    total += 20000u;
    g_total = total;
    float complex *buf = calloc(total, sizeof(float complex));
    static uint8_t sym[BCE_MAX_SYMBOLS];
    if (!buf)
        return -1;

    size_t at = 20000u;
    for (unsigned int k = 0u; k < N_KINDS; k++)
    {
        const unsigned int sps = k == K_2M ? SPS_2M : SPS_1M;
        for (unsigned int idx = 0u; idx < k_count[k]; idx++, at += k_slot[k])
            for (unsigned int c = 0u; c < N_CHANNELS; c++)
            {
                unsigned int nsym = packet_symbols(k, c, idx, sym);
                if ((size_t)(nsym + 12u) * sps + 1000u > k_slot[k])
                    return -1;
                double off = (double)ble_rf_channel_freq_hz(g_rf[c]) - (double)LO_HZ;
                size_t start = at + 500u + (idx % OFFSETS) * (sps / OFFSETS);
                add_symbols(sym, nsym, sps, off, start, buf);
            }
    }

    uint32_t lcg = 0xC0FFEEu;
    for (size_t i = 0u; i < total; i++)
    {
        float re = 0.0f, im = 0.0f;
        for (int q = 0; q < 4; q++)
        {
            re += (float)test_lcg_next(&lcg) / 8388608.0f - 1.0f;
            im += (float)test_lcg_next(&lcg) / 8388608.0f - 1.0f;
        }
        buf[i] += 0.005f * (re + im * I);
    }
    int rc = test_write_wav_fixture(path, FS_HZ, LO_HZ, total, buffer_sample, buf);
    free(buf);
    return rc;
}

typedef struct
{
    pthread_mutex_t mu;
    unsigned int seen[N_KINDS][N_CHANNELS][MAX_PKTS];
    unsigned int bad;
} rx_t;

static void on_ble(const ble_event_t *ev, void *user)
{
    rx_t *rx = user;
    pthread_mutex_lock(&rx->mu);
    int matched = 0;
    for (unsigned int c = 0u; c < N_CHANNELS && !matched; c++)
    {
        if (ev->meta.center_frequency_hz != ble_rf_channel_freq_hz(g_rf[c]) ||
            ev->frame.access_address != (uint32_t)BLE_ADVERTISING_AA)
            continue;
        uint8_t air[BLE_PDU_MAX_BYTES + BLE_CRC_BYTES];
        unsigned int nb = ev->frame.raw_pdu_bytes;
        memcpy(air, ev->frame.raw_pdu, nb);
        ble_dewhiten(air, nb, (uint8_t)g_adv_ch[c]);
        for (unsigned int k = 0u; k < N_KINDS && !matched; k++)
            for (unsigned int idx = 0u; idx < k_count[k]; idx++)
            {
                uint8_t pdu[2u + ADV_PAYLOAD_LEN];
                make_pdu(pdu, k, c, idx);
                if (nb == sizeof(pdu) + BLE_CRC_BYTES &&
                    memcmp(air, pdu, sizeof(pdu)) == 0 &&
                    ev->frame.phy == k_phy[k])
                {
                    rx->seen[k][c][idx]++;
                    matched = 1;
                    break;
                }
            }
    }
    if (!matched)
        rx->bad++;
    pthread_mutex_unlock(&rx->mu);
}

/* Run one scenario; fills got[kind] with decoded packets (all channels). */
static void run_scenario(const char *path, const char *tag, int ble_only,
                         unsigned int phys, unsigned int got[N_KINDS])
{
    rx_t rx;
    memset(&rx, 0, sizeof(rx));
    pthread_mutex_init(&rx.mu, NULL);
    session_t s;
    memset(&s, 0, sizeof(s));
    session_config_t cfg = {
        .device_type = RADIO_DEVICE_FILE,
        .device_id = path,
        .file_exhaustive = 1,
    };
    session_ble_config_t lcfg = {.enforce_crc = 1u, .phys = phys};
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
    if (rc == 0)
        CHECK(session_run(&s) == 0, "%s: session_run", tag);
    CHECK(session_dropped_blocks(&s) == 0ul, "%s: dropped blocks", tag);

    printf("   %s:", tag);
    for (unsigned int k = 0u; k < N_KINDS; k++)
    {
        got[k] = 0u;
        for (unsigned int c = 0u; c < N_CHANNELS; c++)
            for (unsigned int i = 0u; i < k_count[k]; i++)
            {
                CHECK(rx.seen[k][c][i] <= 1u, "%s: %s rf%u pkt %u decoded %u times",
                      tag, k_name[k], g_rf[c], i, rx.seen[k][c][i]);
                got[k] += rx.seen[k][c][i] ? 1u : 0u;
            }
        printf("  %s %u/%u", k_name[k], got[k], N_CHANNELS * k_count[k]);
    }
    printf("\n");
    CHECK(rx.bad == 0u, "%s: %u unexpected/garbled BLE events", tag, rx.bad);
    session_destroy(&s);
    pthread_mutex_destroy(&rx.mu);
}

int main(void)
{
    char path[256];
    test_tmp_path(path, sizeof(path), "test_e2e_ble_phys");
    if (write_capture(path) != 0)
    {
        printf("FAIL could not synthesise capture\n");
        return 1;
    }

    unsigned int got[N_KINDS];
    const unsigned int n = N_CHANNELS * 16u;

    run_scenario(path, "ble-only all PHYs", 1, LE_PHY_MASK_ALL, got);
    CHECK(got[K_1M] * 4u >= n, "1M: %u/%u (want >= 25%%)", got[K_1M], n);
    CHECK(got[K_2M] * 4u >= n, "2M: %u/%u (want >= 25%%)", got[K_2M], n);
    CHECK(got[K_S8] * 10u >= n * 9u, "S=8: %u/%u (want >= 90%%)", got[K_S8], n);
    /* S=2 is barely coded, so like 1M it decodes only at the timing
     * offsets the timing-recovery-free demodulator likes (the gathered
     * 2 Msps stream of a 2 MHz bin is harsher there than hybrid's). */
    CHECK(got[K_S2] * 4u >= n, "S=2: %u/%u (want >= 25%%)", got[K_S2], n);
    unsigned int got_1m_all = got[K_1M];

    run_scenario(path, "ble-only 1M only", 1, LE_PHY_MASK_1M, got);
    CHECK(got[K_2M] == 0u && got[K_S8] == 0u && got[K_S2] == 0u,
          "1M only: other PHYs decoded");
    CHECK(got[K_1M] == got_1m_all, "1M only: %u 1M frames, %u with all PHYs",
          got[K_1M], got_1m_all);

    run_scenario(path, "hybrid all PHYs", 0, LE_PHY_MASK_ALL, got);
    CHECK(got[K_2M] * 4u >= n, "hybrid 2M: %u/%u (want >= 25%%)", got[K_2M], n);
    CHECK(got[K_S8] * 10u >= n * 9u, "hybrid S=8: %u/%u", got[K_S8], n);
    CHECK(got[K_1M] * 4u >= n, "hybrid 1M: %u/%u", got[K_1M], n);
    CHECK(got[K_S2] * 2u >= n, "hybrid S=2: %u/%u", got[K_S2], n);

    if (getenv("E2E_KEEP"))
        printf("   capture kept at %s\n", path);
    else
        unlink(path);
    return test_finish("test_e2e_ble_phys");
}

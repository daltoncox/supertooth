/* LE Coded PHY receiver tests: Viterbi round trip and error correction,
 * full packets (S=8 and S=2, advertising and data) through
 * ble_coded_decoder_push() from soft symbols with noise, and no false
 * frames from noise. Packets come from the independent reference
 * transmitter in tests/common/ble_coded_encode.h. */
#include <math.h>
#include <stdio.h>
#include <stdint.h>
#include <string.h>

#include "ble_coded_decoder.h"
#include "ble_codec.h"
#include "ble_coded_encode.h"
#include "test_assert.h"

#define CH 9u
#define AA_D 0x9E3C5A77u
#define INIT_D 0x2C4A6Eu

static uint32_t g_rng = 0x1234567u;
static float urand(void)
{
    g_rng = g_rng * 1664525u + 1013904223u;
    return ((float)(g_rng >> 8) + 0.5f) / 16777216.0f;
}
static float gauss(void)
{
    float u1 = urand(), u2 = urand();
    return sqrtf(-2.0f * logf(u1)) * cosf(6.2831853f * u2);
}

/* Soft symbol for air symbol @p v: +-pi/2 (h = 0.5) plus noise. */
static float soft_of(uint8_t v, float sigma)
{
    return (v ? 1.5708f : -1.5708f) + sigma * gauss();
}

static void test_viterbi(void)
{
    static uint8_t info[600], out[603], surv[603];
    static float llr[2 * 603];
    static bce_stream_t s;

    for (unsigned int i = 0; i < 600u; i++)
        info[i] = (uint8_t)(urand() > 0.5f);
    s.n = 0u;
    bce_block(&s, info, 600u, 2u);   /* S=2: one symbol per coded bit */
    TEST_ASSERT(s.n == 2u * 603u);
    for (unsigned int i = 0; i < s.n; i++)
        llr[i] = s.sym[i] ? 1.0f : -1.0f;
    ble_coded_viterbi(llr, 603u, true, surv, out);
    TEST_ASSERT(memcmp(out, info, 600u) == 0);
    TEST_ASSERT(out[600] == 0u && out[601] == 0u && out[602] == 0u);

    /* Flip every 17th coded bit (~6%): the K=4 code corrects them. */
    for (unsigned int i = 5u; i < s.n; i += 17u)
        llr[i] = -llr[i];
    ble_coded_viterbi(llr, 603u, true, surv, out);
    TEST_ASSERT(memcmp(out, info, 600u) == 0);

    /* Untruncated decode of a prefix recovers its leading bits. */
    for (unsigned int i = 0; i < s.n; i++)
        llr[i] = s.sym[i] ? 1.0f : -1.0f;
    ble_coded_viterbi(llr, 64u, false, surv, out);
    TEST_ASSERT(memcmp(out, info, 48u) == 0);
}

typedef struct {
    ble_frame_t frames[8];
    unsigned int n;
} got_t;

static void feed(ble_coded_decoder_t *d, const bce_stream_t *s, float sigma,
                 got_t *got)
{
    for (unsigned int i = 0; i < s->n; i++)
    {
        if (ble_coded_decoder_push(d, soft_of(s->sym[i], sigma)) !=
            BLE_VALID_PACKET)
            continue;
        ble_frame_t f;
        while (ble_coded_decoder_get_frame(d, &f) == 0)
            if (got->n < 8u)
                got->frames[got->n++] = f;
    }
}

static void put_noise(bce_stream_t *s, unsigned int n)
{
    for (unsigned int i = 0; i < n; i++)
        bce_put(s, urand() > 0.5f);
}

static void test_packets(float sigma)
{
    static bce_stream_t s;
    ble_coded_decoder_t d;
    TEST_ASSERT(ble_coded_decoder_init(&d, CH) == 0);

    /* Data PDU (S=8), data PDU (S=2), empty PDU (S=8), advertising (S=2). */
    const uint8_t data1[] = {0x02u, 5u, 0xDEu, 0xADu, 0xBEu, 0xEFu, 0x42u};
    const uint8_t data2[] = {0x0Eu, 3u, 0x11u, 0x22u, 0x33u};
    const uint8_t empty[] = {0x01u, 0u};
    const uint8_t adv[] = {BLE_PDU_ADV_IND, 8u, 1, 2, 3, 4, 5, 6, 0x02, 0x0A};
    s.n = 0u;
    put_noise(&s, 333u);
    bce_packet(&s, AA_D, data1, sizeof(data1), CH, INIT_D, 8u);
    put_noise(&s, 150u);
    bce_packet(&s, AA_D, data2, sizeof(data2), CH, INIT_D, 2u);
    put_noise(&s, 97u);
    bce_packet(&s, AA_D, empty, sizeof(empty), CH, INIT_D, 8u);
    put_noise(&s, 61u);
    bce_packet(&s, BLE_ADVERTISING_AA, adv, sizeof(adv), CH, BLE_CRC_INIT_ADV, 2u);
    put_noise(&s, 400u);

    got_t got;
    memset(&got, 0, sizeof(got));
    feed(&d, &s, sigma, &got);
    TEST_ASSERT(got.n == 4u);
    if (got.n != 4u)
    {
        printf("  sigma %.2f: %u frames\n", (double)sigma, got.n);
        ble_coded_decoder_free(&d);
        return;
    }

    const receiver_phy_t phys[4] = {RECEIVER_PHY_LE_CODED_S8,
                                    RECEIVER_PHY_LE_CODED_S2,
                                    RECEIVER_PHY_LE_CODED_S8,
                                    RECEIVER_PHY_LE_CODED_S2};
    const uint8_t *pdus[4] = {data1, data2, empty, adv};
    const unsigned int lens[4] = {sizeof(data1), sizeof(data2), sizeof(empty),
                                  sizeof(adv)};
    for (unsigned int k = 0; k < 4u; k++)
    {
        ble_frame_t f = got.frames[k];
        TEST_ASSERT(f.phy == phys[k]);
        TEST_ASSERT(f.raw_pdu_bytes == lens[k] + BLE_CRC_BYTES);
        if (k < 3u)
        {
            TEST_ASSERT(f.kind == BLE_FRAME_DATA && f.access_address == AA_D);
            f.crc_init = INIT_D;   /* as the registry would stamp it */
        }
        else
            TEST_ASSERT(f.kind == BLE_FRAME_ADVERTISING);
        /* The PDU + CRC must be exactly what was sent. */
        uint8_t dw[BLE_PDU_MAX_BYTES + BLE_CRC_BYTES];
        memcpy(dw, f.raw_pdu, f.raw_pdu_bytes);
        ble_dewhiten(dw, f.raw_pdu_bytes, CH);
        TEST_ASSERT(memcmp(dw, pdus[k], lens[k]) == 0);
        TEST_ASSERT(ble_crc_calc(dw, lens[k], k < 3u ? INIT_D : BLE_CRC_INIT_ADV) ==
                    ble_extract_crc(&dw[lens[k]]));
        f.crc_ok = k < 3u ? 1u : 0u;   /* data: the registry's stamp */
        ble_packet_t pkt;
        TEST_ASSERT(ble_decode_frame(&f, CH, &pkt) == 0);
        TEST_ASSERT(ble_verify_crc(&pkt));
        TEST_ASSERT(pkt.phy == phys[k]);
        if (k == 0u)
            TEST_ASSERT(pkt.pdu.data.payload_len == 5u &&
                        memcmp(pkt.pdu.data.payload, &pdus[0][2], 5u) == 0);
    }
    ble_coded_decoder_free(&d);
}

/* Many S=8 packets at a raw symbol error rate around 16%: the soft
 * decoder must still get nearly all of them through (CRC-exact). */
static unsigned int run_many(float sigma, unsigned int S, unsigned int count)
{
    static bce_stream_t s;
    ble_coded_decoder_t d;
    TEST_ASSERT(ble_coded_decoder_init(&d, CH) == 0);
    unsigned int ok = 0u;
    for (unsigned int p = 0; p < count; p++)
    {
        uint8_t pdu[2 + 20];
        pdu[0] = 0x02u;
        pdu[1] = 20u;
        for (unsigned int i = 0; i < 20u; i++)
            pdu[2 + i] = (uint8_t)(urand() * 256.0f);
        s.n = 0u;
        put_noise(&s, 50u + (unsigned int)(urand() * 200.0f));
        bce_packet(&s, AA_D, pdu, sizeof(pdu), CH, INIT_D, S);
        put_noise(&s, 40u);
        got_t got;
        memset(&got, 0, sizeof(got));
        feed(&d, &s, sigma, &got);
        for (unsigned int k = 0; k < got.n; k++)
        {
            uint8_t dw[BLE_PDU_MAX_BYTES + BLE_CRC_BYTES];
            memcpy(dw, got.frames[k].raw_pdu, got.frames[k].raw_pdu_bytes);
            ble_dewhiten(dw, got.frames[k].raw_pdu_bytes, CH);
            if (got.frames[k].raw_pdu_bytes == sizeof(pdu) + 3u &&
                memcmp(dw, pdu, sizeof(pdu)) == 0 &&
                ble_crc_calc(dw, sizeof(pdu), INIT_D) == ble_extract_crc(&dw[sizeof(pdu)]))
                ok++;
        }
    }
    ble_coded_decoder_free(&d);
    return ok;
}

static void test_low_snr(void)
{
    unsigned int s8 = run_many(1.6f, 8u, 200u);
    unsigned int s2 = run_many(0.9f, 2u, 200u);
    printf("  low SNR: S=8 %u/200 (sigma 1.6), S=2 %u/200 (sigma 0.9)\n", s8, s2);
    TEST_ASSERT(s8 >= 180u);
    TEST_ASSERT(s2 >= 180u);
}

static void test_noise_only(void)
{
    ble_coded_decoder_t d;
    TEST_ASSERT(ble_coded_decoder_init(&d, CH) == 0);
    unsigned int frames = 0u;
    for (unsigned int i = 0; i < 3000000u; i++)
    {
        if (ble_coded_decoder_push(&d, gauss()) == BLE_VALID_PACKET)
        {
            ble_frame_t f;
            while (ble_coded_decoder_get_frame(&d, &f) == 0)
                frames++;
        }
    }
    /* Random symbols rarely survive preamble + block 1 quality + AA +
     * header checks; the registry's CRC gate drops what does. */
    printf("  noise: %u frames / 3M symbols\n", frames);
    TEST_ASSERT(frames <= 3u);
    ble_coded_decoder_free(&d);
}

int main(void)
{
    test_viterbi();
    test_packets(0.0f);
    test_packets(0.8f);   /* ~2.5% raw symbol errors */
    test_packets(1.4f);   /* ~13% raw symbol errors: S=8 territory */
    test_low_snr();
    test_noise_only();
    return test_finish("test_ble_coded");
}

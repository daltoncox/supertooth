/* BirriaSDR backend logic that needs no dongle: -g LNA,LPF,DIG parsing, the
 * fixed rate set and the session windows it allows, the gap clock advance
 * (wall time, and the fixed loss of a local overrun) and the 14-bit sample
 * scaling. Rate-set checks on the session layout run only when the backend is compiled in (HAVE_BIRRIASDR); elsewhere the type
 * has no backend and no rate constraint. */
#include <complex.h>
#include <math.h>
#include <stdint.h>
#include <string.h>

#include "birria_stream.h"
#include "radio_common.h"
#include "session.h"
#include "test_assert.h"

static void test_gain_parsing(void)
{
    radio_gain_spec_t g;
    char err[128];

    memset(&g, 0xA5, sizeof(g));
    TEST_ASSERT(radio_parse_gain_spec(RADIO_DEVICE_BIRRIA, "3,4,0", &g, err,
                                      sizeof(err)) == 0);
    TEST_ASSERT(g.present == 1 && g.birria_lna == 3 && g.birria_lpf == 4 &&
                g.birria_dig == 0);
    TEST_ASSERT(radio_parse_gain_spec(RADIO_DEVICE_BIRRIA, "0,0,0", &g, NULL, 0) == 0);
    TEST_ASSERT(radio_parse_gain_spec(RADIO_DEVICE_BIRRIA, "5,8,12", &g, NULL, 0) == 0);
    TEST_ASSERT(g.birria_lna == 5 && g.birria_lpf == 8 && g.birria_dig == 12);

    static const char *const bad[] = {
        "6,4,0", "3,9,0", "3,4,13", "-1,4,0", "3,4", "3", "3,4,0,1",
        "3,,0", ",4,0", "3,4,", "a,4,0", "3,4,0x", "", "3 ,4,0",
    };
    for (size_t i = 0u; i < sizeof(bad) / sizeof(bad[0]); i++)
    {
        err[0] = '\0';
        CHECK(radio_parse_gain_spec(RADIO_DEVICE_BIRRIA, bad[i], &g, err,
                                    sizeof(err)) != 0,
              "'%s' should be rejected", bad[i]);
        CHECK(err[0] != '\0', "'%s' gave no message", bad[i]);
    }

    radio_gain_spec_t d;
    radio_gain_default(&d);
    TEST_ASSERT(d.present == 0);
    TEST_ASSERT(d.birria_lna == RADIO_BIRRIA_LNA_DEFAULT &&
                d.birria_lpf == RADIO_BIRRIA_LPF_DEFAULT &&
                d.birria_dig == RADIO_BIRRIA_DIG_DEFAULT);
}

static void test_rates(void)
{
    TEST_ASSERT(birria_rate_supported(10000000u));
    TEST_ASSERT(birria_rate_supported(20000000u));
    TEST_ASSERT(birria_rate_supported(40000000u));
    TEST_ASSERT(birria_rate_supported(80000000u));
    TEST_ASSERT(!birria_rate_supported(0u));
    TEST_ASSERT(!birria_rate_supported(4000000u));
    TEST_ASSERT(!birria_rate_supported(30000000u));
    TEST_ASSERT(!birria_rate_supported(79000000u));
    TEST_ASSERT(!birria_rate_supported(160000000u));

    /* Radios without a rate set take anything up to their ceiling. */
    TEST_ASSERT(radio_rate_supported(RADIO_DEVICE_FILE, 30000000u));
    TEST_ASSERT(!radio_rate_supported(RADIO_DEVICE_FILE, 0u));
    TEST_ASSERT(!radio_rate_supported(RADIO_DEVICE_FILE, 81000000u));

#if HAVE_BIRRIASDR
    TEST_ASSERT(radio_rate_supported(RADIO_DEVICE_BIRRIA, 80000000u));
    TEST_ASSERT(!radio_rate_supported(RADIO_DEVICE_BIRRIA, 30000000u));

    /* Session windows: only spans that are exactly 10/20/40/80 MHz. */
    TEST_ASSERT(session_validate_layout(RADIO_DEVICE_BIRRIA, 0, 1,
                                        SESSION_REF_BREDR, 0u, 79u) ==
                SESSION_LAYOUT_OK);
    TEST_ASSERT(session_validate_layout(RADIO_DEVICE_BIRRIA, 0, 1,
                                        SESSION_REF_BREDR, 0u, 40u) ==
                SESSION_LAYOUT_OK);
    /* A width file replay stages but that is no BirriaSDR rate. */
    {
        unsigned int file_counts[128];
        size_t nf = session_supported_counts(RADIO_DEVICE_FILE, SESSION_REF_BREDR,
                                             file_counts, 128u);
        unsigned int odd_width = 0u;
        for (size_t i = 0u; i < nf && !odd_width; i++)
            if (!birria_rate_supported(file_counts[i] * 1000000u) &&
                file_counts[i] != 79u && file_counts[i] * 1000000u >= 10000000u)
                odd_width = file_counts[i];
        TEST_ASSERT(odd_width != 0u);
        CHECK(session_validate_layout(RADIO_DEVICE_BIRRIA, 0, 1, SESSION_REF_BREDR,
                                      0u, odd_width) == SESSION_LAYOUT_RATE_UNSUPPORTED,
              "BR/EDR width %u should need an unsupported rate", odd_width);
    }
    TEST_ASSERT(session_validate_layout(RADIO_DEVICE_BIRRIA, 1, 0,
                                        SESSION_REF_BLE, 0u, 40u) ==
                SESSION_LAYOUT_OK);
    TEST_ASSERT(session_validate_layout(RADIO_DEVICE_BIRRIA, 1, 0,
                                        SESSION_REF_BLE, 0u, 20u) ==
                SESSION_LAYOUT_OK);
    TEST_ASSERT(session_validate_layout(RADIO_DEVICE_BIRRIA, 1, 0,
                                        SESSION_REF_BLE, 0u, 16u) ==
                SESSION_LAYOUT_RATE_UNSUPPORTED);

    /* Every offered count is valid, and the widest is the full band. */
    unsigned int counts[128];
    size_t n = session_supported_counts(RADIO_DEVICE_BIRRIA, SESSION_REF_BREDR,
                                        counts, 128u);
    TEST_ASSERT(n > 0u);
    for (size_t i = 0u; i < n; i++)
        CHECK(counts[i] == 10u || counts[i] == 20u || counts[i] == 40u ||
                  counts[i] == 79u,
              "unexpected BR/EDR count %u", counts[i]);
    TEST_ASSERT(n > 0u && counts[n - 1u] == 79u);
    TEST_ASSERT(session_default_bredr_count(RADIO_DEVICE_BIRRIA) == 79u);
    TEST_ASSERT(session_default_ble_count(RADIO_DEVICE_BIRRIA) == 40u);
#endif
}

static void test_gap_advance(void)
{
    /* 10 ms at 80 Msps = 800000 samples, 16384 of them delivered. */
    CHECK_U64("gap 10ms", birria_gap_advance(10000000ull, 80000000u, 16384u),
              800000u - 16384u);
    /* Rounds to the nearest sample. */
    CHECK_U64("gap round", birria_gap_advance(1ull, 80000000u, 0u), 0u);
    CHECK_U64("gap round up", birria_gap_advance(7ull, 80000000u, 0u), 1u);
    /* Never negative: the burst can outrun the clock estimate. */
    CHECK_U64("gap clamp", birria_gap_advance(100000ull, 80000000u, 16384u), 0u);
    /* No 64-bit overflow on long gaps (an hour at 80 Msps). */
    CHECK_U64("gap hour", birria_gap_advance(3600ull * 1000000000ull, 80000000u, 0u),
              3600ull * 80000000ull);
    CHECK_U64("gap 1.5s", birria_gap_advance(1500000000ull, 20000000u, 1000u),
              30000000u - 1000u);
}

static void test_overrun_loss(void)
{
    /* 80/40 Msps: the 61440-sample backlog + 3.8 us of restart dead time.
     * At 80 Msps that is 0.773 ms = 1.24 slots: the live slot-phase jump
     * (-145 us mod 625 us) every gap caused before it was accounted for. */
    CHECK_U64("loss 80M", birria_overrun_loss(80000000u), 61440u + 304u);
    CHECK_U64("loss 40M", birria_overrun_loss(40000000u), 61440u + 152u);
    /* 10/20 Msps: a unit is half a sample (packed records). */
    CHECK_U64("loss 20M", birria_overrun_loss(20000000u), 30720u + 76u);
    CHECK_U64("loss 10M", birria_overrun_loss(10000000u), 30720u + 38u);
    /* The case it replaces: queued post-gap data arrives ~0.2 ms after the
     * last pre-gap callback, so the wall estimate is far short of it. */
    TEST_ASSERT(birria_gap_advance(200000ull, 80000000u, 16384u) <
                birria_overrun_loss(80000000u) / 20u);
}

static void test_iq14(void)
{
    const int16_t iq[8] = {-8192, 8191, 0, -1, 4096, -4096, 1, 0};
    float complex out[4];
    birria_convert_iq14(out, iq, 0u, 4u);
    TEST_ASSERT(crealf(out[0]) == -1.0f);
    TEST_ASSERT(fabsf(cimagf(out[0]) - 8191.0f / 8192.0f) < 1e-7f);
    TEST_ASSERT(crealf(out[1]) == 0.0f && cimagf(out[1]) == -1.0f / 8192.0f);
    TEST_ASSERT(crealf(out[2]) == 0.5f && cimagf(out[2]) == -0.5f);
    /* @p first offsets in complex samples. */
    birria_convert_iq14(out, iq, 3u, 1u);
    TEST_ASSERT(crealf(out[0]) == 1.0f / 8192.0f && cimagf(out[0]) == 0.0f);
}

int main(void)
{
    test_gain_parsing();
    test_rates();
    test_gap_advance();
    test_overrun_loss();
    test_iq14();
    return test_finish("test_birria_stream");
}

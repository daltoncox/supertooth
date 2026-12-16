/* Channel-layout tests for the unified session (no RF hardware required).
 *
 * Verifies:
 *  - session_tune: LO / sample-rate derivation for the BR/EDR grid
 *    (even N, half-MHz LO) and the BLE grid (2N MHz, whole-MHz LO,
 *    BLE-only sessions).
 *  - session_create_channels_for_test: processor counts when only BLE is
 *    enabled, only BR/EDR enabled, and hybrid (shared 1 MHz bank: BLE fans
 *    out over the BR/EDR window; BLE-ref hybrid tunes are rejected).
 *  - RF <-> LE channel mapping helpers used by the fan-out math.
 */
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "channelizer_service_internal.h"
#include "session.h"
#include "test_assert.h"

static int make_device_session(session_t *s, radio_device_type_t device,
                               unsigned int bottom, unsigned int count,
                               session_protocol_ref_t ref, int enable_ble,
                               int enable_bredr)
{
    session_config_t cfg = { .device_type = device, .device_id = NULL, .debug = 0 };
    if (session_init(s, &cfg) != 0)
        return -1;
    if (enable_ble)
    {
        session_ble_config_t bc = { .enforce_crc = 1u };
        session_enable_ble(s, &bc, NULL, NULL);
    }
    if (enable_bredr)
    {
        session_bredr_config_t bc = { 0 };
        session_enable_bredr(s, &bc, NULL, NULL);
    }
    return session_tune(s, ref, bottom, count);
}

static int make_session(session_t *s, unsigned int bottom, unsigned int count,
                        session_protocol_ref_t ref, int enable_ble, int enable_bredr)
{
    return make_device_session(s, RADIO_DEVICE_HACKRF, bottom, count, ref,
                               enable_ble, enable_bredr);
}

/* bladeRF-backed sessions for ceiling tests (80 Msps via 8-bit oversample).
 * Compiles in every flag combination; the ceiling checks using it are
 * HAVE-gated. */
static int make_bladerf_session(session_t *s, unsigned int bottom,
                                unsigned int count,
                                session_protocol_ref_t ref, int enable_ble,
                                int enable_bredr)
{
    return make_device_session(s, RADIO_DEVICE_BLADERF, bottom, count, ref,
                               enable_ble, enable_bredr);
}

/* File-replay sessions see the generic 80 Msps ceiling (wideband tunes). */
static int make_file_session(session_t *s, unsigned int bottom,
                              unsigned int count, session_protocol_ref_t ref,
                              int enable_ble, int enable_bredr)
{
    return make_device_session(s, RADIO_DEVICE_FILE, bottom, count, ref,
                               enable_ble, enable_bredr);
}

static void test_tune_layout(void)
{
    /* BR/EDR grid: even N, LO at a half-MHz, rate = N MHz. */
    {
        session_t s;
        memset(&s, 0, sizeof(s));
        CHECK_U64("bredr N=20 b=0 tune", make_session(&s, 0, 20, SESSION_REF_BREDR, 0, 1), 0);
        CHECK_U64("bredr N=20 b=0 LO", s.lo_frequency_hz, 2411500000ULL);
        CHECK_U64("bredr N=20 b=0 rate", s.sample_rate_hz, 20000000u);
        session_destroy(&s);
    }
    {
        session_t s;
        memset(&s, 0, sizeof(s));
        make_session(&s, 40, 4, SESSION_REF_BREDR, 0, 1);
        CHECK_U64("bredr N=4 b=40 LO", s.lo_frequency_hz, 2443500000ULL);
        CHECK_U64("bredr N=4 b=40 rate", s.sample_rate_hz, 4000000u);
        session_destroy(&s);
    }
    {
        session_t s;
        memset(&s, 0, sizeof(s));
        make_session(&s, 0, 2, SESSION_REF_BREDR, 0, 1);
        CHECK_U64("bredr N=2 b=0 rate (4 Msps)", s.sample_rate_hz, 4000000u);
        session_destroy(&s);
    }

    /* "all" mode (c=79): full 0..78 band at 80 Msps, LO on the exact band
     * centre (2441 MHz, whole MHz, so no half-channel premix). */
    {
        session_t s;
        memset(&s, 0, sizeof(s));
        CHECK_U64("all b=0 c=79 tune",
                  make_file_session(&s, 0, 79, SESSION_REF_BREDR, 0, 1), 0);
        CHECK_U64("all b=0 c=79 LO", s.lo_frequency_hz, 2441000000ULL);
        CHECK_U64("all b=0 c=79 rate", s.sample_rate_hz, 80000000u);
        session_destroy(&s);
    }

    /* BLE grid: 2N MHz window, whole-MHz LO. */
    {
        session_t s;
        memset(&s, 0, sizeof(s));
        make_session(&s, 0, 10, SESSION_REF_BLE, 1, 0);
        CHECK_U64("ble k0 n10 LO", s.lo_frequency_hz, 2411000000ULL);
        CHECK_U64("ble k0 n10 rate", s.sample_rate_hz, 20000000u);
        session_destroy(&s);
    }
    {
        session_t s;
        memset(&s, 0, sizeof(s));
        make_session(&s, 18, 2, SESSION_REF_BLE, 1, 0);
        CHECK_U64("ble k18 n2 LO", s.lo_frequency_hz, 2439000000ULL);
        CHECK_U64("ble k18 n2 rate", s.sample_rate_hz, 4000000u);
        session_destroy(&s);
    }
}

static void test_processor_counts(void)
{
    /* BLE-only: every LE RF channel in the window gets a processor. */
    {
        session_t s;
        memset(&s, 0, sizeof(s));
        make_session(&s, 0, 10, SESSION_REF_BLE, 1, 0);
        size_t ble_n = 0, bredr_n = 0;
        CHECK_U64("ble-only setup",
                  session_create_channels_for_test(&s, &ble_n, &bredr_n), 0);
        CHECK_U64("ble-only ble count", ble_n, 10u);
        CHECK_U64("ble-only bredr count", bredr_n, 0u);
        session_destroy(&s);
    }

    /* BR/EDR-only: every BR/EDR channel inside the capture span. */
    {
        session_t s;
        memset(&s, 0, sizeof(s));
        make_session(&s, 0, 20, SESSION_REF_BREDR, 0, 1);
        size_t ble_n = 0, bredr_n = 0;
        CHECK_U64("bredr-only setup",
                  session_create_channels_for_test(&s, &ble_n, &bredr_n), 0);
        CHECK_U64("bredr-only bredr count", bredr_n, 20u);
        CHECK_U64("bredr-only ble count", ble_n, 0u);
        session_destroy(&s);
    }

    /* Hybrid BR/EDR-ref: BLE fans out over the shared 1 MHz service (no
     * second bank). */
    {
        session_t s;
        memset(&s, 0, sizeof(s));
        make_session(&s, 0, 20, SESSION_REF_BREDR, 1, 1);
        size_t ble_n = 0, bredr_n = 0;
        CHECK_U64("hybrid bredr-ref setup",
                  session_create_channels_for_test(&s, &ble_n, &bredr_n), 0);
        CHECK_U64("hybrid bredr-ref bredr count", bredr_n, 20u);
        CHECK_U64("hybrid bredr-ref ble count", ble_n, 10u);
        /* Shared topology: one 20-bin 1 MHz bank, one RF reader total,
         * BLE workers stride the 1 MHz bins directly. */
        CHECK_U64("hybrid shared M==20", s.chan_svc->M, 20u);
        CHECK_U64("hybrid shared grid 1MHz",
                  s.chan_svc->grid_actual_hz, 1000000u);
        CHECK_U64("hybrid shared single rf reader",
                  s.dispatcher->reader_count, 1u);
        for (size_t i = 0u; i < ble_n; i++)
            CHECK_U64("hybrid shared ble stride 1",
                      s.ble_channels[i].rx.reader.view_stride, 1u);
        session_destroy(&s);
    }

    /* Hybrid BLE-ref no longer exists: BLE fans out from the shared 1 MHz
     * bank, so a BLE-grid tune with both protocols enabled is rejected. */
    {
        session_t s;
        memset(&s, 0, sizeof(s));
        CHECK_U64("hybrid ble-ref rejected",
                  make_session(&s, 0, 10, SESSION_REF_BLE, 1, 1), -1);
        session_destroy(&s);
    }

    /* Invalid configs are rejected. */
    {
        session_t s;
        memset(&s, 0, sizeof(s));
        CHECK_U64("ble count=0 rejected", make_session(&s, 0, 0, SESSION_REF_BLE, 1, 0), -1);
        session_destroy(&s);
    }
    {
        session_t s;
        memset(&s, 0, sizeof(s));
        CHECK_U64("ble window overflow rejected",
                  make_session(&s, 39, 2, SESSION_REF_BLE, 1, 0), -1);
        session_destroy(&s);
    }
    {
        session_t s;
        memset(&s, 0, sizeof(s));
        CHECK_U64("ble count>40 rejected",
                  make_session(&s, 0, 41, SESSION_REF_BLE, 1, 0), -1);
        session_destroy(&s);
    }
    {
        session_t s;
        memset(&s, 0, sizeof(s));
        CHECK_U64("ble 80Msps over ceiling rejected",
                  make_session(&s, 0, 40, SESSION_REF_BLE, 1, 0),
#if HAVE_HACKRF
                  -1);
#else
                  /* HackRF compiled out: the HACKRF type falls back to the
                   * generic 80 Msps ceiling, so the tune succeeds. The
                   * live-ceiling behavior is covered by the bladeRF block
                   * below when HAVE_BLADERF. */
                  0);
#endif
        session_destroy(&s);
    }
    {
        session_t s;
        memset(&s, 0, sizeof(s));
        CHECK_U64("bredr window overflow rejected",
                  make_session(&s, 78, 2, SESSION_REF_BREDR, 0, 1), -1);
        session_destroy(&s);
    }
    {
        session_t s;
        memset(&s, 0, sizeof(s));
        CHECK_U64("bredr count>79 rejected",
                  make_session(&s, 0, 80, SESSION_REF_BREDR, 0, 1), -1);
        session_destroy(&s);
    }
    {
        session_t s;
        memset(&s, 0, sizeof(s));
        CHECK_U64("all on hackrf over ceiling rejected",
                  make_session(&s, 0, 79, SESSION_REF_BREDR, 0, 1),
#if HAVE_HACKRF
                  -1);
#else
                  /* See "ble 80Msps over ceiling" above: without the
                   * HackRF ceiling the fallback admits the tune. */
                  0);
#endif
        session_destroy(&s);
    }
    {
        session_t s;
        memset(&s, 0, sizeof(s));
        CHECK_U64("all with bottom!=0 rejected",
                  make_file_session(&s, 1, 79, SESSION_REF_BREDR, 0, 1), -1);
        session_destroy(&s);
    }
    CHECK_U64("tune NULL session rejected",
              session_tune(NULL, SESSION_REF_BLE, 0u, 2u), -1);
}

static void test_wideband_windows(void)
{
    /* Offered-width allowlist (UI policy, unchanged from the lane era): even
     * C<=20, else C%K==0 with even C/K<=20 for K=ceil(C/20), plus 79
     * ("all": full 0..78 band at 80 Msps, LO 2441 MHz). 80 as a count is
     * still rejected (band holds 79). */
    static const unsigned int valid[] = {
        2u, 4u, 6u, 8u, 10u, 12u, 14u, 16u, 18u, 20u,
        24u, 28u, 32u, 36u, 40u, 42u, 48u, 54u, 60u, 64u, 72u,
        79u,
    };
    for (unsigned int c = 2u; c <= 80u; c += 2u)
    {
        int expect = 0;
        for (size_t i = 0u; i < sizeof(valid) / sizeof(valid[0]); i++)
            if (valid[i] == c)
                expect = 1;
        char name[64];
        snprintf(name, sizeof(name), "bredr C=%u plan", c);
        CHECK_U64(name, channelizer_service_valid_bredr_count(c), expect);
    }
    CHECK_U64("bredr C=79 plan (all)",
              channelizer_service_valid_bredr_count(79u), 1u);
    CHECK_U64("bredr C=80 rejected",
              channelizer_service_valid_bredr_count(80u), 0u);

    /* 40ch hybrid on file replay: one M=40 bank, 40 BR/EDR + 20 BLE. */
    {
        session_t s;
        memset(&s, 0, sizeof(s));
        CHECK_U64("wideband 40ch tune",
                  make_file_session(&s, 0, 40, SESSION_REF_BREDR, 1, 1), 0);
        size_t ble_n = 0, bredr_n = 0;
        CHECK_U64("wideband 40ch setup",
                  session_create_channels_for_test(&s, &ble_n, &bredr_n), 0);
        CHECK_U64("wideband 40ch M", s.chan_svc->M, 40u);
        CHECK_U64("wideband 40ch workers >= 1", s.chan_svc->workers >= 1u, 1u);
        CHECK_U64("wideband 40ch bredr count", bredr_n, 40u);
        CHECK_U64("wideband 40ch ble count", ble_n, 20u);
        CHECK_U64("wideband 40ch rf readers", s.dispatcher->reader_count, 1u);
        for (size_t i = 0u; i < bredr_n; i++)
        {
            if (s.bredr_channels[i].rx.reader.view_M != 40u ||
                s.bredr_channels[i].rx.reader.view_decimation != 20u)
            {
                printf("FAIL wideband 40ch bredr[%zu] M/decim\n", i);
                g_failures++;
                break;
            }
            if (s.bredr_channels[i].rx.reader.view_bin >= 40u)
            {
                printf("FAIL wideband 40ch bredr[%zu] bin range\n", i);
                g_failures++;
                break;
            }
        }
        session_destroy(&s);
    }

    /* 72ch hybrid on file replay: one M=72 bank. */
    {
        session_t s;
        memset(&s, 0, sizeof(s));
        CHECK_U64("wideband 72ch tune",
                  make_file_session(&s, 0, 72, SESSION_REF_BREDR, 1, 1), 0);
        size_t ble_n = 0, bredr_n = 0;
        CHECK_U64("wideband 72ch setup",
                  session_create_channels_for_test(&s, &ble_n, &bredr_n), 0);
        CHECK_U64("wideband 72ch M", s.chan_svc->M, 72u);
        CHECK_U64("wideband 72ch bredr count", bredr_n, 72u);
        session_destroy(&s);
    }

    /* "all" hybrid on file replay: 80 Msps, one M=80 bank, LO 2441 MHz
     * (whole MHz: no half-channel premix), 79 BR/EDR + 40 BLE. */
    {
        session_t s;
        memset(&s, 0, sizeof(s));
        CHECK_U64("all 79ch tune",
                  make_file_session(&s, 0, 79, SESSION_REF_BREDR, 1, 1), 0);
        CHECK_U64("all 79ch LO", s.lo_frequency_hz, 2441000000ULL);
        CHECK_U64("all 79ch rate", s.sample_rate_hz, 80000000u);
        size_t ble_n = 0, bredr_n = 0;
        CHECK_U64("all 79ch setup",
                  session_create_channels_for_test(&s, &ble_n, &bredr_n), 0);
        CHECK_U64("all 79ch M", s.chan_svc->M, 80u);
        CHECK_U64("all 79ch rf readers", s.dispatcher->reader_count, 1u);
        CHECK_U64("all 79ch grid", s.chan_svc->grid_actual_hz, 1000000u);
        CHECK_U64("all 79ch bredr count", bredr_n, 79u);
        CHECK_U64("all 79ch ble count", ble_n, 40u);
        CHECK_U64("all 79ch lo_eff == lo", s.chan_svc->lo_eff_hz,
                  s.lo_frequency_hz);
        for (unsigned int k = 0u; k < s.chan_svc->workers; k++)
            CHECK_U64("all 79ch no premix",
                      s.chan_svc->slice_dsp[k].shift_hz, 0u);
        session_destroy(&s);
    }

    /* "all" bredr-only: 79 BR/EDR processors, no BLE fan-out. */
    {
        session_t s;
        memset(&s, 0, sizeof(s));
        CHECK_U64("all 79ch bredr-only tune",
                  make_file_session(&s, 0, 79, SESSION_REF_BREDR, 0, 1), 0);
        size_t ble_n = 0, bredr_n = 0;
        CHECK_U64("all 79ch bredr-only setup",
                  session_create_channels_for_test(&s, &ble_n, &bredr_n), 0);
        CHECK_U64("all 79ch bredr-only bredr count", bredr_n, 79u);
        CHECK_U64("all 79ch bredr-only ble count", ble_n, 0u);
        session_destroy(&s);
    }

    /* Unsupported wideband counts are rejected even on file replay. */
    {
        session_t s;
        memset(&s, 0, sizeof(s));
        CHECK_U64("wideband C=22 rejected",
                  make_file_session(&s, 0, 22, SESSION_REF_BREDR, 0, 1), -1);
        session_destroy(&s);
    }
    {
        session_t s;
        memset(&s, 0, sizeof(s));
        CHECK_U64("wideband C=78 rejected",
                  make_file_session(&s, 0, 78, SESSION_REF_BREDR, 0, 1), -1);
        session_destroy(&s);
    }

    /* Wideband is gated by the device ceiling: HackRF rejects 40ch. */
#if HAVE_HACKRF
    {
        session_t s;
        memset(&s, 0, sizeof(s));
        CHECK_U64("hackrf 40ch over ceiling rejected",
                  make_session(&s, 0, 40, SESSION_REF_BREDR, 0, 1), -1);
        session_destroy(&s);
    }
#endif

#if HAVE_BLADERF
    /* bladeRF ceiling (80 Msps via 8-bit oversample): 60ch tunes at
     * 60 Msps (K=3, SC16), 64ch tunes at 64 Msps (K=4, SC8), and "all"
     * tunes at 80 Msps (K=4, SC8). */
    {
        session_t s;
        memset(&s, 0, sizeof(s));
        CHECK_U64("bladerf 60ch tune",
                  make_bladerf_session(&s, 0, 60, SESSION_REF_BREDR, 0, 1),
                  0);
        CHECK_U64("bladerf 60ch rate", s.sample_rate_hz, 60000000u);
        session_destroy(&s);
    }
    {
        session_t s;
        memset(&s, 0, sizeof(s));
        CHECK_U64("bladerf 64ch tune",
                  make_bladerf_session(&s, 0, 64, SESSION_REF_BREDR, 0, 1),
                  0);
        CHECK_U64("bladerf 64ch rate", s.sample_rate_hz, 64000000u);
        session_destroy(&s);
    }
    {
        session_t s;
        memset(&s, 0, sizeof(s));
        CHECK_U64("bladerf all tune",
                  make_bladerf_session(&s, 0, 79, SESSION_REF_BREDR, 0, 1),
                  0);
        CHECK_U64("bladerf all rate", s.sample_rate_hz, 80000000u);
        session_destroy(&s);
    }
    {
        session_t s;
        memset(&s, 0, sizeof(s));
        CHECK_U64("bladerf ble 30ch tune",
                  make_bladerf_session(&s, 0, 30, SESSION_REF_BLE, 1, 0),
                  0);
        CHECK_U64("bladerf ble 30ch rate", s.sample_rate_hz, 60000000u);
        session_destroy(&s);
    }
    {
        session_t s;
        memset(&s, 0, sizeof(s));
        CHECK_U64("bladerf ble 40ch tune",
                  make_bladerf_session(&s, 0, 40, SESSION_REF_BLE, 1, 0),
                  0);
        CHECK_U64("bladerf ble 40ch rate", s.sample_rate_hz, 80000000u);
        session_destroy(&s);
    }
#endif

    /* BLE-only wideband: 40 LE RF channels at 80 Msps, K=4, 2 MHz bins. */
    {
        session_t s;
        memset(&s, 0, sizeof(s));
        CHECK_U64("ble wideband 40ch tune",
                  make_file_session(&s, 0, 40, SESSION_REF_BLE, 1, 0), 0);
        size_t ble_n = 0, bredr_n = 0;
        CHECK_U64("ble wideband 40ch setup",
                  session_create_channels_for_test(&s, &ble_n, &bredr_n), 0);
        CHECK_U64("ble wideband 40ch M", s.chan_svc->M, 40u);
        CHECK_U64("ble wideband 40ch grid 2MHz",
                  s.chan_svc->grid_actual_hz, 2000000u);
        CHECK_U64("ble wideband 40ch count", ble_n, 40u);
        /* Default PHYs include LE 2M: every frame (4 Msps), 2M lane on. */
        for (size_t i = 0u; i < ble_n; i++)
        {
            CHECK_U64("ble wideband 2M stride 1",
                      s.ble_channels[i].rx.reader.view_stride, 1u);
            CHECK_U64("ble wideband 2M rate",
                      s.ble_channels[i].rx.rate_hz, 4000000u);
            CHECK_U64("ble wideband 2M lane",
                      s.ble_channels[i].lane_2m.enabled, 1u);
            CHECK_U64("ble wideband 1M lane decim",
                      s.ble_channels[i].lane_1m.decimation,
                      2u * s.ble_channels[i].rx.decimation);
        }
        CHECK_U64("ble wideband phys", session_ble_phys(&s), LE_PHY_MASK_ALL);
        session_destroy(&s);
    }

    /* LE 1M only: stride 2 (2 Msps), no 2M lane. */
    {
        session_t s;
        memset(&s, 0, sizeof(s));
        CHECK_U64("ble wideband 1M tune",
                  make_file_session(&s, 0, 40, SESSION_REF_BLE, 1, 0), 0);
        s.ble_phys = LE_PHY_MASK_1M;
        size_t ble_n = 0, bredr_n = 0;
        CHECK_U64("ble wideband 1M setup",
                  session_create_channels_for_test(&s, &ble_n, &bredr_n), 0);
        for (size_t i = 0u; i < ble_n; i++)
        {
            CHECK_U64("ble wideband stride 2",
                      s.ble_channels[i].rx.reader.view_stride, 2u);
            CHECK_U64("ble wideband 1M no 2M lane",
                      s.ble_channels[i].lane_2m.enabled, 0u);
        }
        session_destroy(&s);
    }

    /* Hybrid: 1 MHz grid at 2 Msps; LE 2M runs on three bins rebuilt at
     * 4 Msps (the 1M lane keeps the 2 Msps bin). */
    {
        session_t s;
        memset(&s, 0, sizeof(s));
        CHECK_U64("hybrid 2M tune",
                  make_file_session(&s, 0, 40, SESSION_REF_BREDR, 1, 1), 0);
        size_t ble_n = 0, bredr_n = 0;
        CHECK_U64("hybrid 2M setup",
                  session_create_channels_for_test(&s, &ble_n, &bredr_n), 0);
        CHECK_U64("hybrid has BLE", ble_n > 0u, 1u);
        for (size_t i = 0u; i < ble_n; i++)
        {
            CHECK_U64("hybrid 2M lane", s.ble_channels[i].lane_2m.enabled, 1u);
            CHECK_U64("hybrid 2M synthesized", s.ble_channels[i].synth_2m, 1u);
            CHECK_U64("hybrid 1M lane decimation",
                      s.ble_channels[i].lane_1m.decimation,
                      s.ble_channels[i].rx.decimation);
        }
        CHECK_U64("hybrid phys", session_ble_phys(&s), LE_PHY_MASK_ALL);
        session_destroy(&s);
    }

    /* BLE-only narrowband keeps the 2 MHz power-saver grid. */
    {
        session_t s;
        memset(&s, 0, sizeof(s));
        make_session(&s, 0, 10, SESSION_REF_BLE, 1, 0);
        s.ble_phys = LE_PHY_MASK_1M;
        size_t ble_n = 0, bredr_n = 0;
        CHECK_U64("ble narrow stride setup",
                  session_create_channels_for_test(&s, &ble_n, &bredr_n), 0);
        CHECK_U64("ble narrow grid 2MHz",
                  s.chan_svc->grid_actual_hz, 2000000u);
        for (size_t i = 0u; i < ble_n; i++)
            CHECK_U64("ble narrow stride 2",
                      s.ble_channels[i].rx.reader.view_stride, 2u);
        session_destroy(&s);
    }
}

static void test_validate_layout(void)
{
    /* Valid combos across devices and modes. */
#if HAVE_HACKRF
    CHECK_U64("valid hackrf bredr 20",
              session_validate_layout(RADIO_DEVICE_HACKRF, 0, 1,
                                      SESSION_REF_BREDR, 0u, 20u),
              SESSION_LAYOUT_OK);
#endif
    CHECK_U64("valid file bredr 40",
              session_validate_layout(RADIO_DEVICE_FILE, 0, 1,
                                      SESSION_REF_BREDR, 0u, 40u),
              SESSION_LAYOUT_OK);
    CHECK_U64("valid file bredr 72",
              session_validate_layout(RADIO_DEVICE_FILE, 0, 1,
                                      SESSION_REF_BREDR, 0u, 72u),
              SESSION_LAYOUT_OK);
    CHECK_U64("valid file bredr all (79)",
              session_validate_layout(RADIO_DEVICE_FILE, 0, 1,
                                      SESSION_REF_BREDR, 0u, 79u),
              SESSION_LAYOUT_OK);
    CHECK_U64("valid file hybrid 40",
              session_validate_layout(RADIO_DEVICE_FILE, 1, 1,
                                      SESSION_REF_BREDR, 0u, 40u),
              SESSION_LAYOUT_OK);
    CHECK_U64("valid file hybrid all (79)",
              session_validate_layout(RADIO_DEVICE_FILE, 1, 1,
                                      SESSION_REF_BREDR, 0u, 79u),
              SESSION_LAYOUT_OK);
    CHECK_U64("valid hackrf ble 10",
              session_validate_layout(RADIO_DEVICE_HACKRF, 1, 0,
                                      SESSION_REF_BLE, 0u, 10u),
              SESSION_LAYOUT_OK);
    CHECK_U64("valid file ble 40",
              session_validate_layout(RADIO_DEVICE_FILE, 1, 0,
                                      SESSION_REF_BLE, 0u, 40u),
              SESSION_LAYOUT_OK);
#if HAVE_BLADERF
    CHECK_U64("valid bladerf bredr 60",
              session_validate_layout(RADIO_DEVICE_BLADERF, 0, 1,
                                      SESSION_REF_BREDR, 0u, 60u),
              SESSION_LAYOUT_OK);
    CHECK_U64("valid bladerf hybrid 60",
              session_validate_layout(RADIO_DEVICE_BLADERF, 1, 1,
                                      SESSION_REF_BREDR, 0u, 60u),
              SESSION_LAYOUT_OK);
    CHECK_U64("valid bladerf ble 30",
              session_validate_layout(RADIO_DEVICE_BLADERF, 1, 0,
                                      SESSION_REF_BLE, 0u, 30u),
              SESSION_LAYOUT_OK);
    CHECK_U64("valid bladerf bredr all (8-bit oversample)",
              session_validate_layout(RADIO_DEVICE_BLADERF, 0, 1,
                                      SESSION_REF_BREDR, 0u, 79u),
              SESSION_LAYOUT_OK);
    CHECK_U64("valid bladerf hybrid all (8-bit oversample)",
              session_validate_layout(RADIO_DEVICE_BLADERF, 1, 1,
                                      SESSION_REF_BREDR, 0u, 79u),
              SESSION_LAYOUT_OK);
    CHECK_U64("valid bladerf ble 40 (8-bit oversample)",
              session_validate_layout(RADIO_DEVICE_BLADERF, 1, 0,
                                      SESSION_REF_BLE, 0u, 40u),
              SESSION_LAYOUT_OK);
#endif

    /* Range failures: empty, band overflow, hybrid BLE-ref. */
    CHECK_U64("count 0 rejected",
              session_validate_layout(RADIO_DEVICE_FILE, 0, 1,
                                      SESSION_REF_BREDR, 0u, 0u),
              SESSION_LAYOUT_BAD_RANGE);
    CHECK_U64("bredr overflow rejected",
              session_validate_layout(RADIO_DEVICE_FILE, 0, 1,
                                      SESSION_REF_BREDR, 78u, 2u),
              SESSION_LAYOUT_BAD_RANGE);
    CHECK_U64("all with bottom!=0 rejected",
              session_validate_layout(RADIO_DEVICE_FILE, 0, 1,
                                      SESSION_REF_BREDR, 1u, 79u),
              SESSION_LAYOUT_BAD_RANGE);
    CHECK_U64("ble overflow rejected",
              session_validate_layout(RADIO_DEVICE_FILE, 1, 0,
                                      SESSION_REF_BLE, 39u, 2u),
              SESSION_LAYOUT_BAD_RANGE);
    CHECK_U64("hybrid ble-ref rejected",
              session_validate_layout(RADIO_DEVICE_FILE, 1, 1,
                                      SESSION_REF_BLE, 0u, 10u),
              SESSION_LAYOUT_BAD_RANGE);

    /* Device ceiling gates wideband on narrowband radios. */
#if HAVE_HACKRF
    CHECK_U64("hackrf 40ch over ceiling",
              session_validate_layout(RADIO_DEVICE_HACKRF, 0, 1,
                                      SESSION_REF_BREDR, 0u, 40u),
              SESSION_LAYOUT_RATE_EXCEEDED);
    CHECK_U64("hackrf all (79) over ceiling",
              session_validate_layout(RADIO_DEVICE_HACKRF, 0, 1,
                                      SESSION_REF_BREDR, 0u, 79u),
              SESSION_LAYOUT_RATE_EXCEEDED);
    CHECK_U64("hackrf ble 20ch over ceiling",
              session_validate_layout(RADIO_DEVICE_HACKRF, 1, 0,
                                      SESSION_REF_BLE, 0u, 20u),
              SESSION_LAYOUT_RATE_EXCEEDED);
#endif
#if HAVE_BLADERF
    CHECK_U64("bladerf 64ch ok (8-bit oversample)",
              session_validate_layout(RADIO_DEVICE_BLADERF, 0, 1,
                                      SESSION_REF_BREDR, 0u, 64u),
              SESSION_LAYOUT_OK);
    CHECK_U64("bladerf all (79) ok (8-bit oversample)",
              session_validate_layout(RADIO_DEVICE_BLADERF, 0, 1,
                                      SESSION_REF_BREDR, 0u, 79u),
              SESSION_LAYOUT_OK);
    CHECK_U64("bladerf ble 32ch ok (8-bit oversample)",
              session_validate_layout(RADIO_DEVICE_BLADERF, 1, 0,
                                      SESSION_REF_BLE, 0u, 32u),
              SESSION_LAYOUT_OK);
#endif

    /* Lane-split gaps fail even where the ceiling allows. */
    CHECK_U64("file 22ch no split",
              session_validate_layout(RADIO_DEVICE_FILE, 0, 1,
                                      SESSION_REF_BREDR, 0u, 22u),
              SESSION_LAYOUT_NO_LANE_SPLIT);
    CHECK_U64("file 78ch no split",
              session_validate_layout(RADIO_DEVICE_FILE, 0, 1,
                                      SESSION_REF_BREDR, 0u, 78u),
              SESSION_LAYOUT_NO_LANE_SPLIT);

    /* Wrappers. */
#if HAVE_HACKRF
    CHECK_U64("default hackrf", session_default_bredr_count(RADIO_DEVICE_HACKRF),
              20u);
#endif
#if HAVE_BLADERF
    CHECK_U64("default bladerf", session_default_bredr_count(RADIO_DEVICE_BLADERF),
              79u);
#endif
    CHECK_U64("default file", session_default_bredr_count(RADIO_DEVICE_FILE),
              79u);
    CHECK_U64("snap 22", session_snap_bredr_count(22u), 20u);
    CHECK_U64("snap 78", session_snap_bredr_count(78u), 72u);
    CHECK_U64("snap 79", session_snap_bredr_count(79u), 79u);
    CHECK_U64("snap 80", session_snap_bredr_count(80u), 79u);
#if HAVE_HACKRF
    CHECK_U64("hackrf max rate", session_device_max_rate_hz(RADIO_DEVICE_HACKRF),
              20000000u);
    CHECK_U64("hackrf type name non-null",
              session_device_type_name(RADIO_DEVICE_HACKRF) != NULL, 1u);
#else
    CHECK_U64("hackrf type name null when compiled out",
              session_device_type_name(RADIO_DEVICE_HACKRF) != NULL, 0u);
#endif
#if HAVE_BLADERF
    CHECK_U64("bladerf max rate", session_device_max_rate_hz(RADIO_DEVICE_BLADERF),
              80000000u);
    CHECK_U64("bladerf type name non-null",
              session_device_type_name(RADIO_DEVICE_BLADERF) != NULL, 1u);
#else
    CHECK_U64("bladerf type name null when compiled out",
              session_device_type_name(RADIO_DEVICE_BLADERF) != NULL, 0u);
#endif

    /* No-drift property: tune agrees with the validator on every case. */
    {
        static const struct {
            int file;
            int ble_en, bredr_en;
            session_protocol_ref_t ref;
            unsigned int bottom, count;
        } cases[] = {
            { 0, 0, 1, SESSION_REF_BREDR, 0u, 20u },
            { 0, 0, 1, SESSION_REF_BREDR, 0u, 40u },
            { 1, 0, 1, SESSION_REF_BREDR, 0u, 40u },
            { 1, 0, 1, SESSION_REF_BREDR, 0u, 72u },
            { 1, 0, 1, SESSION_REF_BREDR, 0u, 79u },
            { 1, 1, 1, SESSION_REF_BREDR, 0u, 79u },
            { 0, 0, 1, SESSION_REF_BREDR, 0u, 79u },
            { 1, 1, 1, SESSION_REF_BREDR, 0u, 40u },
            { 0, 1, 0, SESSION_REF_BLE, 0u, 10u },
            { 1, 1, 0, SESSION_REF_BLE, 0u, 40u },
            { 1, 1, 0, SESSION_REF_BLE, 0u, 20u },
            { 1, 0, 1, SESSION_REF_BREDR, 0u, 22u },
            { 1, 0, 1, SESSION_REF_BREDR, 0u, 78u },
            { 1, 0, 1, SESSION_REF_BREDR, 78u, 2u },
            { 1, 1, 1, SESSION_REF_BLE, 0u, 10u },
            { 1, 0, 1, SESSION_REF_BREDR, 0u, 0u },
        };
        for (size_t i = 0u; i < sizeof(cases) / sizeof(cases[0]); i++)
        {
            radio_device_type_t dev = cases[i].file ? RADIO_DEVICE_FILE
                                                    : RADIO_DEVICE_HACKRF;
            session_layout_status_t want = session_validate_layout(
                dev, cases[i].ble_en, cases[i].bredr_en, cases[i].ref,
                cases[i].bottom, cases[i].count);
            session_t s;
            int tune_rc;
            memset(&s, 0, sizeof(s));
            if (cases[i].file)
                tune_rc = make_file_session(&s, cases[i].bottom,
                                            cases[i].count, cases[i].ref,
                                            cases[i].ble_en,
                                            cases[i].bredr_en);
            else
                tune_rc = make_session(&s, cases[i].bottom, cases[i].count,
                                       cases[i].ref, cases[i].ble_en,
                                       cases[i].bredr_en);
            {
                char name[64];
                snprintf(name, sizeof(name), "tune==validate case %zu", i);
                CHECK_U64(name, tune_rc == 0,
                          want == SESSION_LAYOUT_OK);
            }
            session_destroy(&s);
        }
    }
}

static void test_rf_mapping(void)
{
    CHECK_U64("rf0 -> LE37", ble_channel_number_for_rf(0), 37u);
    CHECK_U64("rf1 -> LE0", ble_channel_number_for_rf(1), 0u);
    CHECK_U64("rf12 -> LE38", ble_channel_number_for_rf(12), 38u);
    CHECK_U64("rf13 -> LE11", ble_channel_number_for_rf(13), 11u);
    CHECK_U64("rf39 -> LE39", ble_channel_number_for_rf(39), 39u);
    CHECK_U64("rf0 is adv", ble_rf_is_advertising(0), 1);
    CHECK_U64("rf12 is adv", ble_rf_is_advertising(12), 1);
    CHECK_U64("rf39 is adv", ble_rf_is_advertising(39), 1);
    CHECK_U64("rf24 not adv", ble_rf_is_advertising(24), 0);
}

/* session_compute_tune() reports exactly what session_tune() applies, and
 * session_supported_counts() lists exactly the counts that validate. */
static void test_compute_tune_and_counts(void)
{
    static const struct {
        session_protocol_ref_t ref;
        unsigned int bottom, count;
        uint32_t lo_hz, rate_hz;
    } cases[] = {
        { SESSION_REF_BREDR, 0u, 20u, 2411500000u, 20000000u },
        { SESSION_REF_BREDR, 0u, 2u,  2402500000u, 4000000u },  /* rate floor */
        { SESSION_REF_BREDR, 0u, 79u, 2441000000u, 80000000u }, /* "all" */
        { SESSION_REF_BLE,   0u, 1u,  2402000000u, 4000000u },
        { SESSION_REF_BLE,   0u, 10u, 2411000000u, 20000000u },
    };
    for (size_t i = 0u; i < sizeof(cases) / sizeof(cases[0]); i++)
    {
        uint32_t lo = 0u, rate = 0u;
        CHECK_TRUE("compute_tune ok",
                   session_compute_tune(cases[i].ref, cases[i].bottom,
                                        cases[i].count, &lo, &rate) ==
                       SESSION_LAYOUT_OK);
        CHECK_U64("compute_tune lo", lo, cases[i].lo_hz);
        CHECK_U64("compute_tune rate", rate, cases[i].rate_hz);

        session_t s;
        memset(&s, 0, sizeof(s));
        int ble = cases[i].ref == SESSION_REF_BLE;
        CHECK_TRUE("compute_tune session",
                   make_file_session(&s, cases[i].bottom, cases[i].count,
                                     cases[i].ref, ble, !ble) == 0);
        CHECK_U64("session lo matches", s.lo_frequency_hz, lo);
        CHECK_U64("session rate matches", s.sample_rate_hz, rate);
        session_destroy(&s);
    }
    uint32_t lo, rate;
    CHECK_TRUE("compute_tune out of band",
               session_compute_tune(SESSION_REF_BREDR, 70u, 10u, &lo, &rate) ==
                   SESSION_LAYOUT_BAD_RANGE);

    static const struct {
        radio_device_type_t device;
        session_protocol_ref_t ref;
    } grids[] = {
        { RADIO_DEVICE_HACKRF, SESSION_REF_BREDR },
        { RADIO_DEVICE_HACKRF, SESSION_REF_BLE },
        { RADIO_DEVICE_FILE,   SESSION_REF_BREDR },
        { RADIO_DEVICE_FILE,   SESSION_REF_BLE },
    };
    for (size_t g = 0u; g < sizeof(grids) / sizeof(grids[0]); g++)
    {
        const int le = grids[g].ref == SESSION_REF_BLE;
        unsigned int counts[BREDR_SESSION_MAX_CHANNELS];
        size_t n = session_supported_counts(grids[g].device, grids[g].ref,
                                            counts, BREDR_SESSION_MAX_CHANNELS);
        CHECK_TRUE("supported counts nonempty", n > 0u);
        size_t k = 0u;
        for (unsigned int c = 1u; c <= BREDR_SESSION_MAX_CHANNELS; c++)
        {
            int offered = (le || (c & 1u) == 0u || c == BREDR_SESSION_MAX_CHANNELS) &&
                          session_validate_layout(grids[g].device, le, !le,
                                                  grids[g].ref, 0u, c) ==
                              SESSION_LAYOUT_OK;
            if (!offered)
                continue;
            CHECK_TRUE("supported count listed in order", k < n && counts[k] == c);
            k++;
        }
        CHECK_U64("supported count total", n, k);
        CHECK_U64("widest supported is the default", counts[n - 1u],
                  le ? session_default_ble_count(grids[g].device)
                     : session_default_bredr_count(grids[g].device));
    }
}

int main(void)
{
    test_tune_layout();
    test_processor_counts();
    test_wideband_windows();
    test_validate_layout();
    test_rf_mapping();
    test_compute_tune_and_counts();

    return test_finish("test_channel_layout");
}

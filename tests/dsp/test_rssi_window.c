/* RSSI measurement tests (no RF hardware required).
 *
 * Regression cover for the polyphase-channelizer RSSI work:
 *
 *  - rssi_access_code_window: BR/EDR RSSI is measured over the
 *    access code at detection time.  The decoder cannot know a packet's true
 *    length (the header is whitened until CLK1-6 is recovered) and completes
 *    after a fixed maximum-length body, so averaging at completion dilutes
 *    every packet with up to 5 slots of post-packet channel content -- idle
 *    floor, interference, or nothing at all when the block-end clamp leaves
 *    the window entirely past the packet (~30 dB of packet-to-packet scatter
 *    measured live for one stationary device).  The access code is constant-
 *    envelope GFSK for every packet type, so a fixed window ending at
 *    detection measures the same physical quantity per packet.
 *
 *  - channelizer_bank gain uniformity: reported RSSI must not depend on which
 *    bin a packet landed in, nor on the capture span, because BR/EDR hops
 *    across every channel in the window.
 */
#include <complex.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

#include "channelizer_bank.h"
#include "channelizer_slice.h"
#include "rssi_measurements.h"
#include "test_assert.h"

/* Production block geometry: the channelizer service emits CAP/M - 2 frames. */
#define BLOCK_SAMPLES 13105u
#define SPS           2u
#define PKT_BITS      68u   /* preamble + 64-bit sync word */
#define AC_SPAN       (PKT_BITS * SPS)   /* samples covered by the AC window */

/* --------------------------------------------------------------------------
 * The access-code window: RSSI is measured over the fixed AC span ending at
 * detection, so every packet type reports the same physical quantity.
 * -------------------------------------------------------------------------- */
static void test_access_code_window(void)
{
    unsigned int start = 0u, end = 0u;

    /* Detection completing at sample 1336 covers the preceding AC span. */
    rssi_access_code_window(1336u, AC_SPAN, BLOCK_SAMPLES,
                            &start, &end);
    CHECK(start == 1336u - AC_SPAN, "ac start %u, expected %u", start,
          1336u - AC_SPAN);
    CHECK(end == 1336u, "ac end %u, expected 1336", end);

    /* An access code that began before this block reports the part present. */
    rssi_access_code_window(100u, AC_SPAN, BLOCK_SAMPLES,
                            &start, &end);
    CHECK(start == 0u, "straddling ac start %u, expected 0", start);
    CHECK(end == 100u, "straddling ac end %u, expected 100", end);

    /* The end is clamped to what the buffer actually holds. */
    rssi_access_code_window(BLOCK_SAMPLES + 500u, AC_SPAN, BLOCK_SAMPLES,
                            &start, &end);
    CHECK(end == BLOCK_SAMPLES, "clamped ac end %u, expected %u", end,
          BLOCK_SAMPLES);
    CHECK(start == BLOCK_SAMPLES - AC_SPAN, "clamped ac start %u, expected %u",
          start, BLOCK_SAMPLES - AC_SPAN);
}

/* --------------------------------------------------------------------------
 * The property that matters: identical packets report identical RSSI
 * regardless of where in the block they land.
 * -------------------------------------------------------------------------- */
static void test_rssi_independent_of_block_position(void)
{
    static const unsigned int starts[] = {50u, 250u, 600u, 1200u, 2400u,
                                          3600u, 4800u, 6000u, 6400u};
    const size_t nstarts = sizeof(starts) / sizeof(starts[0]);

    float complex *buf = malloc(BLOCK_SAMPLES * sizeof(float complex));
    if (!buf)
    {
        printf("FAIL out of memory\n");
        g_failures++;
        return;
    }

    double lo = 1e300, hi = -1e300;

    for (size_t i = 0u; i < nstarts; i++)
    {
        unsigned int b0   = starts[i];
        unsigned int s_lo = b0 * SPS;
        unsigned int s_hi = (b0 + PKT_BITS) * SPS;

        /* Unit-amplitude access code, -40 dB elsewhere. */
        for (unsigned int k = 0u; k < BLOCK_SAMPLES; k++)
            buf[k] = (k >= s_lo && k < s_hi) ? 1.0f : 0.01f;

        unsigned int start = 0u, end = 0u;
        rssi_access_code_window(s_hi, AC_SPAN, BLOCK_SAMPLES, &start, &end);

        float rssi = rssi_window_dbr(buf, start, end);
        CHECK(!isnan(rssi), "packet at bit %u produced no RSSI", b0);
        if (rssi < lo) lo = rssi;
        if (rssi > hi) hi = rssi;
    }

    CHECK(hi - lo < 0.5, "RSSI spread %.2f dB across block positions "
          "(expected < 0.5)", hi - lo);

    free(buf);
}

/* --------------------------------------------------------------------------
 * Bank gain must not depend on bin or span
 * -------------------------------------------------------------------------- */
static void make_tone(float complex *buf, size_t n, double freq_hz, double fs)
{
    double w = 2.0 * M_PI * freq_hz / fs;
    for (size_t i = 0u; i < n; i++)
        buf[i] = cexp(I * w * (double)i);
}

static double bin_power(channelizer_bank_t *q, const float complex *in,
                        size_t n, unsigned int bin)
{
    size_t maxf = channelizer_bank_max_frames(q, n);
    float complex *out = malloc(maxf * q->M * sizeof(float complex));
    if (!out)
        return 0.0;

    channelizer_bank_reset(q);
    unsigned int frames = 0u;
    channelizer_bank_execute(q, in, n, out, &frames, NULL);

    double acc = 0.0;
    unsigned int cnt = 0u;
    for (unsigned int f = 64u; f < frames; f++) /* skip the filter transient */
    {
        float complex v = out[(size_t)f * q->M + bin];
        acc += crealf(v) * crealf(v) + cimagf(v) * cimagf(v);
        cnt++;
    }
    free(out);
    return cnt ? acc / (double)cnt : 0.0;
}

/* Same measurement through the production slice path (premix + bank). */
static double slice_bin_power(channelizer_slice_t *q, const float complex *in,
                              size_t n, unsigned int bin)
{
    unsigned int frames = (unsigned int)(n / q->bank.M2);
    float complex *out = malloc((size_t)frames * q->bank.M *
                                sizeof(float complex));
    if (!out)
        return 0.0;

    channelizer_slice_execute(q, NULL, 0u, in, n, 0ull, 0u, frames, out);

    double acc = 0.0;
    unsigned int cnt = 0u;
    for (unsigned int f = 64u; f < frames; f++) /* skip the filter transient */
    {
        float complex v = out[(size_t)f * q->bank.M + bin];
        acc += crealf(v) * crealf(v) + cimagf(v) * cimagf(v);
        cnt++;
    }
    free(out);
    return cnt ? acc / (double)cnt : 0.0;
}

static void test_bank_gain_uniformity(void)
{
    const size_t n = 40000u;
    float complex *in = malloc(n * sizeof(float complex));
    if (!in)
    {
        printf("FAIL out of memory\n");
        g_failures++;
        return;
    }

    /* Production BR/EDR tuning: 20 channels, LO on a half-MHz boundary so
     * the grid-residual premix is active. Mirrors the service: the slice
     * processor premixes onto the raster and runs the NCO-free bank. */
    uint32_t lo_hz = 2411500000u;
    channelizer_slice_t q;
    CHECK(channelizer_slice_init(&q, 20000000u, lo_hz,
                                 CHANNELIZER_BANK_GRID_BR_EDR_HZ,
                                 CHANNELIZER_BANK_DEFAULT_M,
                                 CHANNELIZER_BANK_DEFAULT_AS) == 0,
          "channelizer_slice_init failed%s", "");
    CHECK(q.shift_hz != 0, "premix inactive (shift %d)", (int)q.shift_hz);

    double lo = 1e300, hi = -1e300;
    unsigned int mapped = 0u;
    for (unsigned int c = 0u; c < 79u; c++)
    {
        uint32_t center = 2402000000u + c * 1000000u;
        int bin = channelizer_bank_bin_for_center(q.bank.M, q.bank.lo_eff_hz,
                                                  center,
                                                  CHANNELIZER_BANK_GRID_BR_EDR_HZ);
        if (bin < 0)
            continue;

        make_tone(in, n, (double)center - (double)lo_hz, 20000000.0);
        double db = 10.0 * log10(slice_bin_power(&q, in, n,
                                                 (unsigned int)bin) + 1e-300);
        if (db < lo) lo = db;
        if (db > hi) hi = db;
        mapped++;
    }
    CHECK(mapped == 20u, "mapped %u channels, expected 20", mapped);
    CHECK(hi - lo < 0.25, "per-bin gain spread %.4f dB (expected < 0.25)",
          hi - lo);
    double ref_db = lo;
    channelizer_slice_destroy(&q);

    /* Wideband "all" window: one M=80 bank at 80 Msps replaces the old four
     * 20-bin lanes. Every one of the 79 BR/EDR channels must read the same
     * level, and that level must match the 20-channel window so RSSI stays
     * comparable across window widths. */
    {
        const size_t nw = 80000u;
        float complex *win = malloc(nw * sizeof(float complex));
        channelizer_slice_t w;
        CHECK(win != NULL, "out of memory%s", "");
        CHECK(win && channelizer_slice_init(&w, 80000000u, 2441000000u,
                                            CHANNELIZER_BANK_GRID_BR_EDR_HZ,
                                            CHANNELIZER_BANK_DEFAULT_M,
                                            CHANNELIZER_BANK_DEFAULT_AS) == 0,
              "wideband slice init failed%s", "");
        if (win)
        {
            double wlo = 1e300, whi = -1e300;
            unsigned int wmapped = 0u;
            for (unsigned int c = 0u; c < 79u; c++)
            {
                uint32_t center = 2402000000u + c * 1000000u;
                int bin = channelizer_bank_bin_for_center(
                    w.bank.M, w.bank.lo_eff_hz, center,
                    CHANNELIZER_BANK_GRID_BR_EDR_HZ);
                if (bin < 0)
                    continue;
                make_tone(win, nw, (double)center - 2441000000.0, 80000000.0);
                double db = 10.0 * log10(slice_bin_power(
                    &w, win, nw, (unsigned int)bin) + 1e-300);
                if (db < wlo) wlo = db;
                if (db > whi) whi = db;
                wmapped++;
            }
            CHECK(wmapped == 79u, "wideband mapped %u channels, expected 79",
                  wmapped);
            CHECK(whi - wlo < 0.25,
                  "wideband per-bin gain spread %.4f dB (expected < 0.25)",
                  whi - wlo);
            CHECK(fabs(wlo - ref_db) < 0.25,
                  "wideband level %.4f dB vs 20-ch %.4f dB", wlo, ref_db);
            channelizer_slice_destroy(&w);
        }
        free(win);
    }

    /* The bank normalises to unity for any bin count, so the fixed dBr offset
     * in CHANNELIZER_BANK_RSSI_CAL_DB keeps RSSI span-independent. */
    static const unsigned int spans_mhz[] = {4u, 8u, 12u, 20u};
    double slo = 1e300, shi = -1e300;
    for (size_t i = 0u; i < sizeof(spans_mhz) / sizeof(spans_mhz[0]); i++)
    {
        unsigned int fs = spans_mhz[i] * 1000000u;
        channelizer_bank_t b;
        if (channelizer_bank_init(&b, fs, 2412000000u,
                                  CHANNELIZER_BANK_GRID_BR_EDR_HZ,
                                  CHANNELIZER_BANK_DEFAULT_M,
                                  CHANNELIZER_BANK_DEFAULT_AS) != 0)
        {
            printf("FAIL bank init at %u MHz\n", spans_mhz[i]);
            g_failures++;
            continue;
        }
        make_tone(in, n, 0.0, (double)fs);
        double db = 10.0 * log10(bin_power(&b, in, n, 0u) + 1e-300);
        if (db < slo) slo = db;
        if (db > shi) shi = db;
        channelizer_bank_destroy(&b);
    }
    CHECK(shi - slo < 0.25, "gain varies %.4f dB across spans (expected < 0.25)",
          shi - slo);

    free(in);
}

/* --------------------------------------------------------------------------
 * RSSI is the raw mean power over the signal window: whatever precedes the
 * window (idle floor, interference) neither enters nor is subtracted from it.
 * Subtracting a per-packet floor estimate amplified tiny floor fluctuations
 * into tens of dB of packet-to-packet scatter for weak devices.
 * -------------------------------------------------------------------------- */
static void test_window_reports_raw_power(void)
{
    const unsigned int N = 256u;
    float complex buf[256];

    /* Idle prefix [0,64) at amplitude 0.1; signal window at 0.4. */
    for (unsigned int k = 0u; k < N; k++)
        buf[k] = (k < 64u) ? 0.1f : 0.4f;
    float rssi = rssi_window_dbr(buf, 64u, N);
    float expected = rssi_from_linear_power(0.4f * 0.4f);
    CHECK(fabsf(rssi - expected) < 0.01f,
          "signal RSSI %.3f dB, expected raw %.3f dB", rssi, expected);

    /* A signal weaker than the preceding floor still reports its power:
     * a decoded packet always carries real signal, and NaN here would show
     * as "--" RSSI for weak-but-present devices. */
    for (unsigned int k = 0u; k < N; k++)
        buf[k] = (k < 64u) ? 0.4f : 0.2f;
    rssi = rssi_window_dbr(buf, 64u, N);
    expected = rssi_from_linear_power(0.2f * 0.2f);
    CHECK(!isnan(rssi), "signal below floor produced no RSSI (NaN)");
    CHECK(fabsf(rssi - expected) < 0.01f,
          "below-floor RSSI %.3f dB, expected raw %.3f dB", rssi, expected);

    /* Empty and all-zero windows are the only invalid measurements. */
    CHECK(isnan(rssi_window_dbr(buf, 10u, 10u)), "empty window must be invalid");
    for (unsigned int k = 0u; k < N; k++)
        buf[k] = 0.0f;
    CHECK(isnan(rssi_window_dbr(buf, 0u, N)), "zero window must be invalid");
}

/* One standard-normal sample via Box-Muller (spare cached between calls). */
static float std_normal(void)
{
    static int   have  = 0;
    static float spare = 0.0f;
    if (have)
    {
        have = 0;
        return spare;
    }
    float u1 = ((float)rand() + 0.5f) / ((float)RAND_MAX + 1.0f);
    float u2 = ((float)rand() + 0.5f) / ((float)RAND_MAX + 1.0f);
    if (u1 < 1e-6f) u1 = 1e-6f;
    float mag = sqrtf(-2.0f * logf(u1));
    float a   = 2.0f * (float)M_PI * u2;
    float g0  = mag * cosf(a);
    float g1  = mag * sinf(a);
    have = 1; spare = g1;
    return g0;
}

/* Fill [0,n) with complex Gaussian noise of total power `power` (E[|x|^2]=power). */
static void fill_complex_gaussian(float complex *buf, unsigned int n, float power)
{
    const float s = sqrtf(power * 0.5f);
    for (unsigned int i = 0u; i < n; i++)
    {
        float re = std_normal() * s;
        float im = std_normal() * s;
        buf[i]   = re + im * I;
    }
}

/* Packet-to-packet RSSI spread for a *fixed-power* packet embedded in
 * noise, for one weak (under the floor) and one strong packet: the raw
 * window power must stay stable across trials. */
static void test_rssi_variance_in_noise(void)
{
    const unsigned int N         = 256u;
    const unsigned int idle      = 64u;
    const unsigned int sig_start = idle + RSSI_DEMOD_DELAY_SAMPLES;
    const unsigned int trials    = 20000u;
    const float        P_n       = 0.40f; /* noise floor power */

    float complex *buf = malloc(N * sizeof(float complex));
    if (!buf)
    {
        printf("FAIL out of memory\n");
        g_failures++;
        return;
    }

    const float sig_powers[] = {0.05f, 10.0f};
    const char *labels[]     = {"weak (~9 dB under floor)", "strong (~14 dB over floor)"};
    const size_t np = sizeof(sig_powers) / sizeof(sig_powers[0]);

    for (size_t p = 0u; p < np; p++)
    {
        const float ampl = sqrtf(sig_powers[p]);
        double lo = 1e300, hi = -1e300, sum = 0.0, sumsq = 0.0;
        unsigned int n = 0u;

        for (unsigned int t = 0u; t < trials; t++)
        {
            fill_complex_gaussian(buf, idle, P_n);
            for (unsigned int i = sig_start; i < N; i++)
            {
                float re = std_normal() * sqrtf(P_n * 0.5f);
                float im = std_normal() * sqrtf(P_n * 0.5f);
                buf[i]   = ampl + re + im * I;
            }

            float rssi = rssi_window_dbr(buf, sig_start, N);
            if (isnan(rssi))
                continue;
            if (rssi < lo) lo = rssi;
            if (rssi > hi) hi = rssi;
            sum += rssi;
            sumsq += rssi * rssi;
            n++;
        }

        double mean = n ? sum / (double)n : 0.0;
        double var  = n ? (sumsq / (double)n - mean * mean) : 0.0;
        double spread = (hi > lo) ? (hi - lo) : 0.0;
        printf("  [%s] spread=%.2f dB std=%.2f dB\n", labels[p], spread,
               var > 0.0 ? sqrt(var) : 0.0);

        CHECK(n == trials, "%u of %u trials produced no RSSI", trials - n, trials);
        CHECK(spread < 3.0, "RSSI spread %.2f dB too high", spread);
    }

    free(buf);
}

/* Fill `rf` (length `cap`) with a continuous constant-envelope MSK signal
 * (BLE-like: deviation = symrate/4) at baseband carrier (baseband_hz+offset_hz).
 * Continuous fill avoids zero-padding artefacts when sliding the RSSI window. */
static void fill_msk_stream(float complex *rf, unsigned int cap,
                            double baseband_hz, double offset_hz,
                            unsigned int sample_rate)
{
    double phase = 0.0;
    double df = 1000000.0 / 4.0;                  /* 1 Msym/s -> 250 kHz dev */
    for (unsigned int n = 0u; n < cap; n++)
    {
        unsigned int b = n / (sample_rate / 1000000u);
        int bit = (b & 1u) ? 1 : 0;
        double freq = baseband_hz + (bit ? 1.0 : -1.0) * df + offset_hz;
        phase += 2.0 * M_PI * freq / (double)sample_rate;
        rf[n] = cosf((float)phase) + I * sinf((float)phase);
    }
}

/* Drive a BLE-like packet through the real polyphase channelizer and measure
 * the captured RSSI under three perturbations, to localise the packet-to-packet
 * RSSI scatter seen in production:
 *   (a) carrier offset from the bin centre (scalloping / LO-grid error),
 *   (b) where the packet lands inside a channelizer block (phase/alignment),
 *   (c) a packet that straddles a channelizer block boundary (window clamp). */
static void test_channelizer_rssi_stability(void)
{
    const unsigned int sample_rate = 20000000u;
    const uint32_t grid = 2000000u;
    const unsigned int M = sample_rate / grid;        /* 10 */
    const unsigned int M2 = M / 2u;                   /* 5  */
    const unsigned int stride = grid / 1000000u;      /* 2  */
    const unsigned int input_decim = M2 * stride;     /* 10 */
    const unsigned int m = CHANNELIZER_BANK_DEFAULT_M;
    const float as = CHANNELIZER_BANK_DEFAULT_AS;
    const unsigned int bin = M / 4u;                  /* mid-span bin */
    const unsigned int sps_rf = sample_rate / 1000000u;
    const unsigned int win_decim = 80u * sps_rf / input_decim; /* one packet len */

    channelizer_bank_t q;
    uint32_t lo_hz = 2402000000u;
    CHECK(channelizer_bank_init(&q, sample_rate, lo_hz, grid, m, as) == 0,
          "channelizer init failed");
    uint32_t center = channelizer_bank_center_for_bin(M, q.lo_eff_hz, bin, grid);
    double baseband_hz = (double)(center - q.lo_eff_hz);

    const unsigned int block_rf = 8192u;
    const unsigned int max_frames = block_rf / M2;
    const size_t out_cap = (size_t)M * (max_frames + 2u);

    float complex *rf = malloc(block_rf * sizeof(float complex));
    float complex *out = malloc(out_cap * sizeof(float complex));
    float complex *decim = malloc((max_frames / stride + 4u) * sizeof(float complex));
    if (!rf || !out || !decim)
    {
        printf("FAIL out of memory\n");
        g_failures++;
        channelizer_bank_destroy(&q);
        return;
    }

    #define BUILD_DECIM() do {                                                  \
        unsigned int frames = 0u;                                              \
        channelizer_bank_execute(&q, rf, block_rf, out, &frames, NULL);        \
        dout = 0u;                                                             \
        for (unsigned int k = 0u; k < frames; k += stride)                    \
            decim[dout++] = out[(size_t)k * M + bin];                          \
    } while (0)

    unsigned int dout = 0u;

    /* (a) carrier offset sweep: continuous signal, fixed window.
     *
     * Realistic offsets: the BR/EDR spec allows +-75 kHz carrier error and a
     * HackRF LO adds ~+-50 kHz (20 ppm), so a fixed device sits at most
     * ~+-150 kHz off bin centre.  Within that range the measured spread must
     * be small (it is a constant per-device bias anyway, not packet-to-packet
     * variance, but it should not move the reading by much).  A full-bin sweep
     * (+-1 MHz) is printed below for channelizer characterisation only; the
     * 2x-oversampled bank keeps it well under 1 dB, but it is not asserted. */
    double off_lo = 1e300, off_hi = -1e300;
    for (int oi = -6; oi <= 6; oi++)
    {
        double offset_hz = (double)oi * 25000.0;      /* -150 .. +150 kHz */
        fill_msk_stream(rf, block_rf, baseband_hz, offset_hz, sample_rate);
        channelizer_bank_reset(&q);
        BUILD_DECIM();
        float rssi = rssi_window_dbr(decim, RSSI_DEMOD_DELAY_SAMPLES,
            RSSI_DEMOD_DELAY_SAMPLES + win_decim);
        if (rssi < off_lo) off_lo = rssi;
        if (rssi > off_hi) off_hi = rssi;
    }
    printf("  [carrier offset +-150 kHz]    RSSI spread = %.2f dB\n",
           off_hi - off_lo);
    CHECK(off_hi - off_lo < 4.0,
          "scalloping spread %.2f dB too high at realistic offsets",
          off_hi - off_lo);

    double full_lo = off_lo, full_hi = off_hi;
    for (int oi = -10; oi <= 10; oi++)
    {
        double offset_hz = (double)oi * 100000.0;     /* -1 .. +1 MHz */
        fill_msk_stream(rf, block_rf, baseband_hz, offset_hz, sample_rate);
        channelizer_bank_reset(&q);
        BUILD_DECIM();
        float rssi = rssi_window_dbr(decim, RSSI_DEMOD_DELAY_SAMPLES,
            RSSI_DEMOD_DELAY_SAMPLES + win_decim);
        if (rssi < full_lo) full_lo = rssi;
        if (rssi > full_hi) full_hi = rssi;
    }
    printf("  [carrier offset -1..+1 MHz]   RSSI spread = %.2f dB "
           "(characterisation, not asserted)\n", full_hi - full_lo);

    /* (b) alignment sweep: slide a fixed window over a continuous stream, at
     * offset 0 and at a realistic +0.5 MHz offset. */
    double ali0_lo = 1e300, ali0_hi = -1e300;
    double ali5_lo = 1e300, ali5_hi = -1e300;
    const unsigned int max_dout = (block_rf / M2) / stride + 2u;
    for (unsigned int start = 320u;
         start + win_decim + RSSI_DEMOD_DELAY_SAMPLES <= max_dout;
         start += 137u)
    {
        fill_msk_stream(rf, block_rf, baseband_hz, 0.0, sample_rate);
        channelizer_bank_reset(&q);
        BUILD_DECIM();
        unsigned int wstart = (start / input_decim) + RSSI_DEMOD_DELAY_SAMPLES;
        unsigned int wend = wstart + win_decim;
        if (wend > dout) wend = dout;
        float rssi = rssi_window_dbr(decim, wstart, wend);
        if (rssi < ali0_lo) ali0_lo = rssi;
        if (rssi > ali0_hi) ali0_hi = rssi;

        fill_msk_stream(rf, block_rf, baseband_hz, 500000.0, sample_rate);
        channelizer_bank_reset(&q);
        BUILD_DECIM();
        wstart = (start / input_decim) + RSSI_DEMOD_DELAY_SAMPLES;
        wend = wstart + win_decim;
        if (wend > dout) wend = dout;
        rssi = rssi_window_dbr(decim, wstart, wend);
        if (rssi < ali5_lo) ali5_lo = rssi;
        if (rssi > ali5_hi) ali5_hi = rssi;
    }
    printf("  [alignment, offset 0]        RSSI spread = %.2f dB\n", ali0_hi - ali0_lo);
    printf("  [alignment, offset +0.5MHz]  RSSI spread = %.2f dB\n", ali5_hi - ali5_lo);
    CHECK(ali0_hi - ali0_lo < 3.0,
          "alignment spread (offset 0) %.2f dB too high", ali0_hi - ali0_lo);
    CHECK(ali5_hi - ali5_lo < 3.0,
          "alignment spread (offset +0.5MHz) %.2f dB too high", ali5_hi - ali5_lo);

    /* (c) straddle: a packet (preceded/followed by idle zeros) split across two
     * consecutive blocks (carry) vs the same packet wholly inside one block. */
    const unsigned int pkt_rf = 80u * sps_rf;
    const unsigned int split = 400u;
    float rssi_ctrl = 0.0f, rssi_strad = 0.0f;

    fill_msk_stream(rf, block_rf, baseband_hz, 0.0, sample_rate);
    channelizer_bank_reset(&q);
    BUILD_DECIM();
    {
        unsigned int wend = pkt_rf / input_decim;
        if (wend > dout) wend = dout;
        rssi_ctrl = rssi_window_dbr(decim, RSSI_DEMOD_DELAY_SAMPLES, wend);
    }

    /* tail in block A, head in block B; frame emits in B with start clamped 0 */
    fill_msk_stream(rf, block_rf, baseband_hz, 0.0, sample_rate);
    for (unsigned int n = 0u; n < block_rf - split; n++) rf[n] = 0.0f + 0.0f * I; /* idle before */
    channelizer_bank_reset(&q);
    BUILD_DECIM();                                   /* block A */
    fill_msk_stream(rf, block_rf, baseband_hz, 0.0, sample_rate);
    for (unsigned int n = split; n < block_rf; n++) rf[n] = 0.0f + 0.0f * I;     /* idle after */
    BUILD_DECIM();                                   /* block B */
    {
        unsigned int wend = split / input_decim + sps_rf / input_decim;
        if (wend > dout) wend = dout;
        rssi_strad = rssi_window_dbr(decim, RSSI_DEMOD_DELAY_SAMPLES, wend);
    }
    printf("  [straddle vs in-block]       delta = %.2f dB (ctrl=%.2f strad=%.2f)\n",
           rssi_strad - rssi_ctrl, rssi_ctrl, rssi_strad);
    CHECK(rssi_strad - rssi_ctrl > -12.0,
          "straddle dilution %.2f dB too high", rssi_strad - rssi_ctrl);

    free(rf); free(out); free(decim);
    channelizer_bank_destroy(&q);
    #undef BUILD_DECIM
}

int main(void)
{
    /* Fixed seed: the Monte Carlo variance test must be reproducible in CI.
     * srand(time(NULL)) made failures non-reproducible and hid regressions. */
    srand(0xC0FFEEu);
    test_access_code_window();
    test_rssi_independent_of_block_position();
    test_bank_gain_uniformity();
    test_window_reports_raw_power();
    test_rssi_variance_in_noise();
    test_channelizer_rssi_stability();

    return test_finish("test_rssi_window");
}

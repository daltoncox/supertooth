/* Time-slice channelizer tests (no RF hardware required).
 *
 * Verifies that channelizer_slice reproduces a single serial
 * channelizer_bank_t exactly when the stream is cut into arbitrary ragged
 * slices (each primed from a short history):
 *  - bit-identical for the no-premix path (M = 80, 40, 20, 4), emitting
 *    either every frame or whole groups of 4 (leftover frames carried over);
 *  - within float tolerance for the premix path (LO off the channel raster),
 *    including a slice whose NCO phase is set from the absolute index;
 *  - the first slice (no history) and tiny slices (< one frame) work;
 *  - the library's priming length covers the shortest history that is still
 *    exact (the 4*m-frame prototype span).
 */
#include <complex.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "channelizer_slice.h"

static int g_failures = 0;

#define CHECK_TRUE(name, cond)                                                \
    do {                                                                      \
        if (!(cond)) {                                                        \
            printf("FAIL %-52s condition false\n", name);                     \
            g_failures++;                                                     \
        }                                                                     \
    } while (0)

static uint32_t g_rng = 12345u;
static uint32_t rnd(void)
{
    g_rng = g_rng * 1664525u + 1013904223u;
    return g_rng >> 8;
}

static float complex *make_stream(size_t n)
{
    float complex *x = malloc(n * sizeof *x);
    for (size_t i = 0; i < n; i++)
        x[i] = ((rnd() & 0xffff) / 32768.0f - 1.0f) +
               I * (((rnd() & 0xffff) / 32768.0f) - 1.0f);
    return x;
}

/* Serial reference: one bank, one call. Returns frame-major output. */
static float complex *serial_ref(const float complex *x, size_t n,
                                 unsigned int Fs, uint32_t lo, uint32_t grid,
                                 unsigned int *frames)
{
    channelizer_bank_t b;
    uint32_t lo_eff = channelizer_bank_grid_align(lo, grid);
    if (channelizer_bank_init(&b, Fs, lo_eff, grid, 4u, 60.0f) != 0)
        return NULL;
    float complex *mixed = malloc(n * sizeof *mixed);
    if (lo_eff != lo)
    {
        nco_crcf nco = nco_crcf_create(LIQUID_NCO);
        double om = ((double)((int32_t)lo_eff - (int32_t)lo) / Fs) * 2.0 * M_PI;
        nco_crcf_set_frequency(nco, (float)om);
        nco_crcf_mix_block_down(nco, (float complex *)x, mixed,
                                (unsigned int)n);
        nco_crcf_destroy(nco);
    }
    else
        memcpy(mixed, x, n * sizeof *mixed);
    size_t cap = (n / b.M2 + 2u) * b.M;
    float complex *out = malloc(cap * sizeof *out);
    channelizer_bank_execute(&b, mixed, n, out, frames, NULL);
    free(mixed);
    channelizer_bank_destroy(&b);
    return out;
}

/* Sliced run mimicking the service feeder: stream cut at random sizes
 * (max_slice); each cut emits whole groups of G frames, leaving the rest
 * pending for the next cut. History is planned with
 * channelizer_slice_plan_hist. Returns the concatenated output and its frame
 * count; hist_frames_override > 0 replaces the library's priming length. */
static float complex *sliced_run(const float complex *x, size_t n,
                                 unsigned int Fs, uint32_t lo, uint32_t grid,
                                 size_t max_slice, unsigned int hist_override,
                                 unsigned int G, unsigned int *frames_total)
{
    channelizer_slice_t q;
    if (channelizer_slice_init(&q, Fs, lo, grid, 4u, 60.0f) != 0)
        return NULL;
    unsigned int hf = hist_override ? hist_override : q.hist_frames;
    const unsigned int M = q.bank.M, M2 = q.bank.M2;
    size_t cap = (n / M2 + 2u) * M;
    float complex *out = malloc(cap * sizeof *out);
    float complex *hist =
        malloc(channelizer_slice_max_hist(M2, hf, G) * sizeof *hist);
    float complex *tmp =
        malloc((max_slice / M2 + G + 4u) * M * sizeof *tmp);
    size_t pos = 0u;
    uint64_t emitted = 0u;
    while (pos < n)
    {
        size_t len = 1u + rnd() % max_slice;
        if (len > n - pos)
            len = n - pos;
        uint64_t avail = (pos + len) / M2;
        uint64_t emit  = ((avail - emitted) / G) * G;
        if (emit > 0u)
        {
            unsigned int prime = 0u;
            size_t hn = channelizer_slice_plan_hist(M2, hf, emitted, pos,
                                                    &prime);
            memcpy(hist, &x[pos - hn], hn * sizeof *hist);
            if (channelizer_slice_execute(&q, hist, hn, &x[pos], len,
                                          pos - hn, prime,
                                          (unsigned int)emit, tmp) != 0)
            {
                free(out); free(hist); free(tmp);
                channelizer_slice_destroy(&q);
                return NULL;
            }
            memcpy(&out[(size_t)emitted * M], tmp,
                   (size_t)emit * M * sizeof *out);
            emitted += emit;
        }
        pos += len;
    }
    free(hist);
    free(tmp);
    channelizer_slice_destroy(&q);
    *frames_total = (unsigned int)emitted;
    return out;
}

static double max_abs_diff(const float complex *a, const float complex *b,
                           size_t n)
{
    double d = 0.0;
    for (size_t i = 0; i < n; i++)
    {
        double e = cabsf(a[i] - b[i]);
        if (e > d)
            d = e;
    }
    return d;
}

static void run_case_g(const char *label, unsigned int Fs, uint32_t lo,
                       uint32_t grid, size_t n, size_t max_slice, int exact,
                       unsigned int G)
{
    float complex *x = make_stream(n);
    unsigned int fr_ref = 0u, fr = 0u;
    float complex *ref = serial_ref(x, n, Fs, lo, grid, &fr_ref);
    float complex *got =
        sliced_run(x, n, Fs, lo, grid, max_slice, 0u, G, &fr);
    char name[96];
    snprintf(name, sizeof name, "%s: ran", label);
    CHECK_TRUE(name, ref && got);
    if (ref && got)
    {
        snprintf(name, sizeof name, "%s: frame count (%u, ref %u, group %u)",
                 label, fr, fr_ref, G);
        CHECK_TRUE(name, fr == (fr_ref / G) * G);
        size_t count = (size_t)(fr < fr_ref ? fr : fr_ref) *
                       (Fs / grid);
        if (exact)
        {
            snprintf(name, sizeof name, "%s: bit-identical", label);
            CHECK_TRUE(name, memcmp(ref, got, count * sizeof *ref) == 0);
            if (memcmp(ref, got, count * sizeof *ref) != 0)
                printf("   max diff %g\n", max_abs_diff(ref, got, count));
        }
        else
        {
            double d = max_abs_diff(ref, got, count);
            snprintf(name, sizeof name, "%s: max diff %.2e < 5e-3", label, d);
            CHECK_TRUE(name, d < 5e-3);
        }
    }
    free(x); free(ref); free(got);
}

/* Every case is run both frame-by-frame (G = 1) and in groups of 4. */
static void run_case(const char *label, unsigned int Fs, uint32_t lo,
                     uint32_t grid, size_t n, size_t max_slice, int exact)
{
    char name[96];
    snprintf(name, sizeof name, "%s [G=1]", label);
    run_case_g(name, Fs, lo, grid, n, max_slice, exact, 1u);
    snprintf(name, sizeof name, "%s [G=4]", label);
    run_case_g(name, Fs, lo, grid, n, max_slice, exact, 4u);
}

/* Smallest priming length (frames) that still reproduces the serial bank
 * exactly, found by shrinking from the library value. */
static void test_history_headroom(void)
{
    const unsigned int Fs = 80000000u, grid = 1000000u;
    const size_t n = 40u * 700u + 11u;
    float complex *x = make_stream(n);
    unsigned int fr_ref = 0u;
    float complex *ref = serial_ref(x, n, Fs, 2441000000u, grid, &fr_ref);
    unsigned int lib = channelizer_slice_hist_frames(4u), min_ok = 0u;
    for (unsigned int h = 0u; h <= lib; h++)
    {
        unsigned int fr = 0u;
        g_rng = 777u;
        float complex *got =
            sliced_run(x, n, Fs, 2441000000u, grid, 600u, h ? h : 0u, 1u,
                       &fr);
        if (h == 0u)
        {   /* hist_override 0 means "library value": skip, use 1 frame min */
            free(got);
            continue;
        }
        int ok = got && fr == fr_ref &&
                 memcmp(ref, got, (size_t)fr * 80u * sizeof *ref) == 0;
        free(got);
        if (ok && min_ok == 0u)
            min_ok = h;
    }
    printf("   history: library=%u frames, minimum exact=%u frames\n", lib,
           min_ok);
    CHECK_TRUE("history: some length is exact", min_ok != 0u);
    CHECK_TRUE("history: library value covers the minimum",
               min_ok != 0u && min_ok <= lib);
    CHECK_TRUE("history: minimum is the 4*m filter span",
               min_ok + 1u >= 4u * 4u);
    free(x); free(ref);
}

int main(void)
{
    /* LO on the raster: bit-exact. 80 Msps "all" case and smaller banks. */
    run_case("M=80 80Msps lo=2441", 80000000u, 2441000000u, 1000000u,
             40u * 2500u + 7u, 5000u, 1);
    run_case("M=40 BLE 2MHz grid", 80000000u, 2442000000u, 2000000u,
             20u * 3000u + 3u, 3000u, 1);
    run_case("M=20 20Msps", 20000000u, 2412000000u, 1000000u,
             10u * 4000u + 9u, 2500u, 1);
    run_case("M=4 4Msps", 4000000u, 2404000000u, 1000000u, 2u * 9000u + 1u,
             1500u, 1);
    /* tiny slices: many shorter than one frame */
    run_case("M=80 tiny slices", 80000000u, 2441000000u, 1000000u,
             40u * 400u + 5u, 37u, 1);
    /* single huge slice == serial */
    run_case("M=80 one slice", 80000000u, 2441000000u, 1000000u, 40u * 900u,
             40u * 900u, 1);
    /* LO off the raster (half-channel premix): NCO phase from absolute idx */
    run_case("M=20 premix lo=2411.5", 20000000u, 2411500000u, 1000000u,
             10u * 3000u + 1u, 4000u, 0);
    run_case("M=80 premix lo=2441.5", 80000000u, 2441500000u, 1000000u,
             40u * 1500u + 2u, 7000u, 0);

    test_history_headroom();

    if (g_failures)
    {
        printf("%d check(s) failed\n", g_failures);
        return 1;
    }
    printf("all channelizer_slice tests passed\n");
    return 0;
}

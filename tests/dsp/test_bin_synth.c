/* bin_synth: rebuild a 3 MHz band at 4 Msps from three adjacent 1 MHz
 * bins of the real hybrid channelizer bank (80 Msps, M = 80).
 *
 *  - tones across +/-1.2 MHz of the centre come out at unit gain, phase-
 *    coherent (residual after the best-fit tone <= -45 dBc);
 *  - tones beyond +/-1.8 MHz are rejected (<= -40 dB);
 *  - the stream fed in ragged blocks is bit-identical to one call, and a
 *    gap in the frame index restarts the history.
 */
#include <complex.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "bin_synth.h"
#include "channelizer_bank.h"
#include "test_assert.h"

#define FS 80000000u
#define LO 2441000000u
#define M 80u
#define FC 2426000000u
#define N_IN (80u * 4000u)

static float complex *g_x, *g_bank;
static float complex *g_rows[3];
static unsigned int g_frames;

/* Channelize a tone at FC + df_hz; rows k-1, k, k+1 into g_rows. */
static void channelize_tone(channelizer_bank_t *b, double df_hz)
{
    channelizer_bank_reset(b);
    const double f = (double)FC - (double)LO + df_hz;
    for (size_t n = 0u; n < N_IN; n++)
        g_x[n] = cexp(I * 2.0 * M_PI * f * (double)n / (double)FS);
    channelizer_bank_execute(b, g_x, N_IN, g_bank, &g_frames, NULL);
    int k = channelizer_bank_bin_for_center(M, LO, FC, 1000000u);
    for (unsigned int j = 0u; j < 3u; j++)
        for (unsigned int t = 0u; t < g_frames; t++)
            g_rows[j][t] = g_bank[t * M + (unsigned int)(k - 1 + (int)j)];
}

/* Gain and residual (dBc) of y against a tone at df_hz (4 Msps). */
static void measure(const float complex *y, unsigned int n, double df_hz,
                    double *gain, double *resid_db)
{
    double complex acc = 0.0;
    const unsigned int n0 = 200u;
    for (unsigned int i = n0; i < n; i++)
        acc += y[i] * cexp(-I * 2.0 * M_PI * df_hz * i / 4e6);
    acc /= (double)(n - n0);
    double p = 0.0;
    for (unsigned int i = n0; i < n; i++)
    {
        double complex e = y[i] - acc * cexp(I * 2.0 * M_PI * df_hz * i / 4e6);
        p += creal(e * conj(e));
    }
    p /= (double)(n - n0);
    *gain = cabs(acc);
    *resid_db = 10.0 * log10(p / (*gain * *gain + 1e-30) + 1e-30);
}

int main(void)
{
    channelizer_bank_t b;
    TEST_ASSERT(channelizer_bank_init(&b, FS, LO, 1000000u, 4u, 60.0f) == 0);
    const unsigned int fmax = N_IN / 40u + 2u;
    g_x = malloc(N_IN * sizeof(*g_x));
    g_bank = malloc((size_t)fmax * M * sizeof(*g_bank));
    for (unsigned int j = 0u; j < 3u; j++)
        g_rows[j] = malloc(fmax * sizeof(float complex));
    float complex *y = malloc(2u * fmax * sizeof(*y));
    float complex *y2 = malloc(2u * fmax * sizeof(*y2));
    bin_synth_t q;
    TEST_ASSERT(bin_synth_init(&q, fmax) == 0);

    double worst_gain = 0.0, worst_resid = -200.0, worst_stop = -200.0;
    for (int i = -18; i <= 18; i++)
    {
        const double df = i * 1e5;
        channelize_tone(&b, df);
        bin_synth_reset(&q);
        TEST_ASSERT(bin_synth_execute(&q, g_rows[0], g_rows[1], g_rows[2],
                                      g_frames, 0u, y) == 0);
        double g, r;
        measure(y, 2u * g_frames, df, &g, &r);
        if (abs(i) <= 12)
        {
            if (fabs(20.0 * log10(g)) > worst_gain)
                worst_gain = fabs(20.0 * log10(g));
            if (r > worst_resid)
                worst_resid = r;
        }
        else if (abs(i) >= 18 && 20.0 * log10(g) > worst_stop)
            worst_stop = 20.0 * log10(g);
    }
    printf("  passband +/-1.2 MHz: |gain| <= %.3f dB, residual <= %.1f dBc;"
           " +/-1.8 MHz: %.1f dB\n", worst_gain, worst_resid, worst_stop);
    CHECK(worst_gain < 0.1, "passband ripple %.3f dB", worst_gain);
    CHECK(worst_resid < -45.0, "residual %.1f dBc", worst_resid);
    CHECK(worst_stop < -40.0, "stopband %.1f dB", worst_stop);

    /* Ragged blocks == one call (absolute frame index carried). */
    channelize_tone(&b, 7.3e5);
    bin_synth_reset(&q);
    bin_synth_execute(&q, g_rows[0], g_rows[1], g_rows[2], g_frames, 0u, y);
    bin_synth_reset(&q);
    unsigned int t = 0u, step = 1u;
    while (t < g_frames)
    {
        unsigned int n = step < g_frames - t ? step : g_frames - t;
        bin_synth_execute(&q, &g_rows[0][t], &g_rows[1][t], &g_rows[2][t],
                          n, t, &y2[2u * t]);
        t += n;
        step = step * 3u % 97u + 1u;
    }
    TEST_ASSERT(memcmp(y, y2, 2u * g_frames * sizeof(*y)) == 0);

    /* A gap restarts the history: same as a fresh object. */
    bin_synth_execute(&q, g_rows[0], g_rows[1], g_rows[2], 100u, 5000u, y);
    bin_synth_reset(&q);
    bin_synth_execute(&q, g_rows[0], g_rows[1], g_rows[2], 100u, 0u, y2);
    TEST_ASSERT(memcmp(y, y2, 200u * sizeof(*y)) == 0);
    TEST_ASSERT(bin_synth_execute(&q, g_rows[0], g_rows[1], g_rows[2],
                                  fmax + 1u, 0u, y) == -1);

    bin_synth_free(&q);
    channelizer_bank_destroy(&b);
    free(g_x); free(g_bank); free(y); free(y2);
    for (unsigned int j = 0u; j < 3u; j++)
        free(g_rows[j]);
    return test_finish("test_bin_synth");
}

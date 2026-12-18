#include "bin_synth.h"

#include <math.h>
#include <stdbool.h>
#include <stdlib.h>
#include <string.h>

/* Raised cosine at 4 samples per (1 MHz) symbol, rolloff 0.6, scaled by
 * 1/2 for the zero-stuffing gain of 2. */
static float rc_tap(int i)
{
    const double beta = 0.6;
    const double t = (double)(i - (int)(BIN_SYNTH_TAPS / 2u)) / 4.0;
    const double s = t == 0.0 ? 1.0 : sin(M_PI * t) / (M_PI * t);
    const double den = 1.0 - 4.0 * beta * beta * t * t;
    const double c = fabs(den) < 1e-9 ? M_PI / 4.0
                                      : cos(M_PI * beta * t) / den;
    return (float)(0.5 * s * c);
}

int bin_synth_init(bin_synth_t *q, unsigned int max_frames)
{
    if (!q || max_frames == 0u)
        return -1;
    memset(q, 0, sizeof(*q));
    /* y[n] = sum_k h[k] xz[n-k], xz zero-stuffed: even n uses even k,
     * odd n odd k; x index t - i. */
    for (unsigned int i = 0u; i <= BIN_SYNTH_HIST; i++)
        q->he[i] = rc_tap((int)(2u * i));
    for (unsigned int i = 0u; i < BIN_SYNTH_HIST; i++)
        q->ho[i] = rc_tap((int)(2u * i + 1u));
    /* Nyquist-4: every 4th tap from the centre is exactly zero (all but
     * the centre); those are even-phase taps, skipped. */
    for (unsigned int i = 0u; i <= BIN_SYNTH_HIST; i++)
        if (((2u * i) % 4u) != (BIN_SYNTH_TAPS / 2u) % 4u ||
            2u * i == BIN_SYNTH_TAPS / 2u)
            q->e_idx[q->ne++] = i;
    const size_t n = (size_t)BIN_SYNTH_HIST + max_frames;
    q->c = calloc(n, sizeof(*q->c));
    q->s = calloc(n, sizeof(*q->s));
    q->d = calloc(n, sizeof(*q->d));
    bool ok = q->c && q->s && q->d;
    for (unsigned int k = 0u; k < 4u; k++)
        ok = ok && (q->acc[k] = calloc(max_frames, sizeof(float complex)));
    if (!ok)
    {
        bin_synth_free(q);
        return -1;
    }
    q->cap = max_frames;
    return 0;
}

void bin_synth_free(bin_synth_t *q)
{
    if (!q)
        return;
    free(q->c);
    free(q->s);
    free(q->d);
    for (unsigned int k = 0u; k < 4u; k++)
        free(q->acc[k]);
    memset(q, 0, sizeof(*q));
}

void bin_synth_reset(bin_synth_t *q)
{
    if (!q || !q->c)
        return;
    memset(q->c, 0, BIN_SYNTH_HIST * sizeof(*q->c));
    memset(q->s, 0, BIN_SYNTH_HIST * sizeof(*q->s));
    memset(q->d, 0, BIN_SYNTH_HIST * sizeof(*q->d));
    q->next_frame = 0u;
}

int bin_synth_execute(bin_synth_t *q, const float complex *lo,
                      const float complex *mid, const float complex *hi,
                      unsigned int frames, uint64_t abs_frame,
                      float complex *y)
{
    if (!q || !q->c || frames > q->cap)
        return -1;
    if (abs_frame != q->next_frame)
        bin_synth_reset(q);
    q->next_frame = abs_frame + frames;

    const unsigned int H = BIN_SYNTH_HIST;
    for (unsigned int t = 0u; t < frames; t++)
    {
        q->c[H + t] = mid[t];
        q->s[H + t] = hi[t] + lo[t];
        q->d[H + t] = hi[t] - lo[t];
    }
    /* Output frame t uses inputs t-12 .. t (buffer index t .. t+12).
     * One tap at a time over the whole block: real taps on interleaved
     * re/im floats, a contiguous multiply-add the compiler vectorizes
     * (measured 2x faster than per-output tap loops). Even phase: only the
     * non-zero taps (Nyquist-4 zeros skipped). */
    const unsigned int nf = 2u * frames;
    float *ce = (float *)q->acc[0], *se = (float *)q->acc[1];
    float *co = (float *)q->acc[2], *dd = (float *)q->acc[3];
    memset(ce, 0, nf * sizeof(float));
    memset(se, 0, nf * sizeof(float));
    memset(co, 0, nf * sizeof(float));
    memset(dd, 0, nf * sizeof(float));
    for (unsigned int k = 0u; k < q->ne; k++)
    {
        const unsigned int i = q->e_idx[k];
        const float h = q->he[i];
        const float *c = (const float *)&q->c[H - i];
        const float *s = (const float *)&q->s[H - i];
        for (unsigned int m = 0u; m < nf; m++)
        {
            ce[m] += h * c[m];
            se[m] += h * s[m];
        }
    }
    for (unsigned int i = 0u; i < H; i++)
    {
        const float h = q->ho[i];
        const float *c = (const float *)&q->c[H - i];
        const float *d = (const float *)&q->d[H - i];
        for (unsigned int m = 0u; m < nf; m++)
        {
            co[m] += h * c[m];
            dd[m] += h * d[m];
        }
    }
    /* Side shift: i^(+-n) with n = 2*(abs_frame + t) (+1): (-1)^t on
     * even samples, (-1)^t * (+-i) on odd ones. */
    for (unsigned int t = 0u; t < frames; t++)
    {
        const float sign = ((abs_frame + t) & 1u) ? -1.0f : 1.0f;
        y[2u * t] = q->acc[0][t] + sign * q->acc[1][t];
        y[2u * t + 1u] = q->acc[2][t] + sign * I * q->acc[3][t];
    }
    memmove(q->c, &q->c[frames], H * sizeof(*q->c));
    memmove(q->s, &q->s[frames], H * sizeof(*q->s));
    memmove(q->d, &q->d[frames], H * sizeof(*q->d));
    return 0;
}

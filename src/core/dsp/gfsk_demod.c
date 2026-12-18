/**
 * @file dsp/gfsk_demod.c
 * @brief See gfsk_demod.h.
 *
 * Performance notes: the phase-step loop is the hot part and is written to
 * auto-vectorize (no loop-carried state, selects instead of branches). It
 * needs the relaxed-float flags src/core/CMakeLists.txt sets on this file.
 * x86-64 builds get AVX2 from the project-wide baseline (SUPERTOOTH_X86_LEVEL;
 * AVX-512 measured no end-to-end gain); arm64 gets NEON, which is always
 * present. On Clang the loop pragma turns a failure to vectorize into a
 * visible warning.
 */

#include "gfsk_demod.h"

#include <math.h>
#include <string.h>

/* Phase steps computed per sub-block before the decision pass. */
#define GFSK_DEMOD_SUB 256u

_Static_assert(GFSK_DEMOD_SAMPLES_PER_SYMBOL == 2u,
               "the symbol decision below is written for 2 samples/symbol");

void gfsk_demod_init(gfsk_demod_t *q)
{
    memset(q, 0, sizeof(*q));
}

/* arg(a * conj(b)): the phase advance between two samples, via a polynomial
 * atan2 (max error ~0.005 rad; only the sign of a short sum is used). */
static inline float phase_step(float complex a, float complex b)
{
    const float re = crealf(a) * crealf(b) + cimagf(a) * cimagf(b);
    const float im = cimagf(a) * crealf(b) - crealf(a) * cimagf(b);
    const float ar = fabsf(re), ai = fabsf(im);
    const float mx = ar > ai ? ar : ai;
    const float mn = ar > ai ? ai : ar;
    const float z  = mn / (mx + 1e-30f);
    float t = z * (0.97239411f - 0.19194795f * z * z); /* atan(z), z in [0,1] */
    t = ai > ar ? 1.57079633f - t : t;                  /* octant  */
    t = re < 0.0f ? 3.14159265f - t : t;                /* quadrant */
    return im < 0.0f ? -t : t;
}

static inline void gfsk_demod_run(gfsk_demod_t *q, const float complex *x,
                                  unsigned int nsym, uint8_t *bits,
                                  float *soft)
{
    float d[2u * GFSK_DEMOD_SUB];

    while (nsym > 0u)
    {
        const unsigned int n  = nsym < GFSK_DEMOD_SUB ? nsym : GFSK_DEMOD_SUB;
        const unsigned int ns = 2u * n;

        /* d[i] = arg(x[i] * conj(x[i-1])), x[-1] carried from last call. */
        d[0] = phase_step(x[0], q->prev);
#if defined(__clang__)
#pragma clang loop vectorize(enable) interleave(enable)
#endif
        for (unsigned int i = 1u; i < ns; i++)
            d[i] = phase_step(x[i], x[i - 1u]);

        /* bit[s] = sign(0.5*d[2s-1] + d[2s] + 0.5*d[2s+1]), delayed.
         * mv[] holds the soft delay line followed by this sub-block's m
         * values, so soft[s] = mv[s] with no per-symbol shifting. */
        float    mv[GFSK_DEMOD_DELAY_BITS + GFSK_DEMOD_SUB];
        float    dprev = q->dprev;
        uint32_t delay = q->delay;
        for (unsigned int s = 0u; s < n; s++)
        {
            const float m = 0.5f * dprev + d[2u * s] + 0.5f * d[2u * s + 1u];
            delay = (delay << 1) | (m > 0.0f ? 1u : 0u);
            bits[s] = (uint8_t)((delay >> GFSK_DEMOD_DELAY_BITS) & 1u);
            dprev = d[2u * s + 1u];
            mv[GFSK_DEMOD_DELAY_BITS + s] = m;
        }
        if (soft)
        {
            memcpy(mv, q->sdelay, sizeof(q->sdelay));
            memcpy(soft, mv, n * sizeof(*soft));
            memcpy(q->sdelay, &mv[n], sizeof(q->sdelay));
        }
        q->dprev = dprev;
        q->delay = delay;
        q->prev  = x[ns - 1u];

        x    += ns;
        bits += n;
        if (soft)
            soft += n;
        nsym -= n;
    }
}

void gfsk_demod_execute(gfsk_demod_t *q, const float complex *x,
                        unsigned int nsym, uint8_t *bits)
{
    gfsk_demod_run(q, x, nsym, bits, NULL);
}

void gfsk_demod_execute_soft(gfsk_demod_t *q, const float complex *x,
                             unsigned int nsym, uint8_t *bits, float *soft)
{
    gfsk_demod_run(q, x, nsym, bits, soft);
}

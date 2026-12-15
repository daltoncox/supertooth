/**
 * @file dsp/gfsk_demod.h
 * @brief Hard-decision GFSK demodulator for the 2 samples-per-symbol channel
 *        streams (BR/EDR basic rate and LE 1M).
 *
 * A filtered phase-difference (FM) discriminator:
 *
 *     d[n]   = arg(x[n] * conj(x[n-1]))     (polynomial atan2 approximation)
 *     bit[s] = sign(0.5*d[2s-1] + d[2s] + 0.5*d[2s+1])
 *
 * i.e. the phase advance integrated over one symbol. No FIR, no allocation.
 * It replaced liquid's cpfskdem (GMSK, k=2, m=3), which cost far more CPU
 * and decoded fewer BR/EDR packets. Phase (rather than the cheaper,
 * amplitude-weighted imag product) is deliberate: on real captures the
 * imag-product variant lost ~15% of LE frames.
 *
 * Decisions pass through a GFSK_DEMOD_DELAY_BITS delay line so the bit
 * stream keeps cpfskdem's latency: the channel processors' timestamp and
 * RSSI-window arithmetic assumes it.
 */
#ifndef GFSK_DEMOD_H
#define GFSK_DEMOD_H

#include <complex.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** Samples per symbol the demodulator expects. */
#define GFSK_DEMOD_SAMPLES_PER_SYMBOL 2u

/** Output latency in bits (matches the cpfskdem it replaced). */
#define GFSK_DEMOD_DELAY_BITS 3u

/** Symbols demodulated per call by the channel processors (stack scratch). */
#define GFSK_DEMOD_CHUNK_SYMBOLS 1024u

typedef struct {
    float complex prev;   /**< last sample of the previous call */
    float         dprev;  /**< last phase step of the previous call */
    uint32_t      delay;  /**< bit delay line, newest bit in bit 0 */
    /** Soft delay line (gfsk_demod_execute_soft), same latency as bits. */
    float         sdelay[GFSK_DEMOD_DELAY_BITS];
} gfsk_demod_t;

void gfsk_demod_init(gfsk_demod_t *q);

/** Demodulate @p nsym symbols (GFSK_DEMOD_SAMPLES_PER_SYMBOL * nsym
 *  samples) into @p bits (one 0/1 per byte). State carries across calls,
 *  so a stream may be fed in pieces. */
void gfsk_demod_execute(gfsk_demod_t *q, const float complex *x,
                        unsigned int nsym, uint8_t *bits);

/** As gfsk_demod_execute(), also writing each symbol's soft value (the
 *  integrated phase advance in radians, positive = 1; bits[s] is its sign)
 *  to @p soft, through the same delay. Bits are identical to
 *  gfsk_demod_execute()'s; do not mix the two calls on one state. */
void gfsk_demod_execute_soft(gfsk_demod_t *q, const float complex *x,
                             unsigned int nsym, uint8_t *bits, float *soft);

#ifdef __cplusplus
}
#endif

#endif /* GFSK_DEMOD_H */

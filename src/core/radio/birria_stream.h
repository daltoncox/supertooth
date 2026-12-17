/**
 * @file birria_stream.h
 * @brief Pure stream helpers of the BirriaSDR backend (no library needed,
 *        so tests build them on every configuration).
 */
#ifndef BIRRIA_STREAM_H
#define BIRRIA_STREAM_H

#include <complex.h>
#include <stdbool.h>
#include <stdint.h>

/** The MT7921's only complex sample rates: 10, 20, 40 and 80 Msps. */
static inline bool birria_rate_supported(uint32_t rate_hz)
{
    return rate_hz == 10000000u || rate_hz == 20000000u ||
           rate_hz == 40000000u || rate_hz == 80000000u;
}

/**
 * Samples to skip on the sample clock across a device gap. The library
 * reports a capture-ring overrun with no length; the next callback brings
 * @p delivered fresh samples. @p elapsed_ns is the wall time since the end of
 * the last callback before the gap, which covered the lost samples and those
 * fresh ones: skip round(elapsed * rate) - delivered, never negative. USB
 * buffering jitter makes this approximate (tens of microseconds), so a
 * tracked BR/EDR clock may slip; the timeline at least stays near real time.
 */
static inline uint64_t birria_gap_advance(uint64_t elapsed_ns, uint32_t rate_hz,
                                          uint64_t delivered)
{
    /* elapsed_ns * rate_hz would overflow 64 bits past ~230 s at 80 Msps. */
    uint64_t whole_s = elapsed_ns / 1000000000ull;
    uint64_t frac_ns = elapsed_ns % 1000000000ull;
    uint64_t expected = whole_s * rate_hz +
                        (frac_ns * rate_hz + 500000000ull) / 1000000000ull;
    return expected > delivered ? expected - delivered : 0u;
}

/** Native int16 I/Q pairs in [-8192, 8191] (14-bit) -> [-1.0, 1.0). */
static inline void birria_convert_iq14(float complex *dst, const void *src,
                                       unsigned int first, unsigned int n)
{
    const int16_t *s = (const int16_t *)src + 2u * first;
    for (unsigned int i = 0u; i < n; i++)
        dst[i] = s[2u * i] * (1.0f / 8192.0f) +
                 (s[2u * i + 1u] * (1.0f / 8192.0f)) * _Complex_I;
}

#endif /* BIRRIA_STREAM_H */

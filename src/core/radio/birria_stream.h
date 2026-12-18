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

/** Firmware state of a local source-overrun gap marker (iq_stream.S). */
#define BIRRIA_FW_SOURCE_OVERRUN 9u
/** The firmware declares an overrun once the capture producer is this many
 *  SRAM address units ahead of the last released USB packet (iq_stream.S
 *  observe_source: 61440 of the 65536-unit ring). */
#define BIRRIA_OVERRUN_BACKLOG_UNITS 61440u
/** RF time lost on top of that backlog: detection latency, the drain of the
 *  in-flight descriptor, the gap marker and the capture restart. Measured on
 *  live 80 Msps captures from the slot phase of a tracked piconet across 34
 *  gaps: 304 +- 227 samples beyond the backlog. */
#define BIRRIA_OVERRUN_DEAD_NS 3800u

/**
 * Samples a local source-overrun gap (firmware state 9) removes from the
 * timeline. Recovery discards every captured sample after the last trusted
 * packet (the in-flight one is held back and dropped by the library), i.e. the
 * whole backlog that triggered the overrun, then restarts the capture. One
 * address unit is one sample at 40/80 Msps and half a sample at 10/20 Msps
 * (packed records: two samples in four words).
 */
static inline uint64_t birria_overrun_loss(uint32_t rate_hz)
{
    uint64_t backlog = rate_hz >= 40000000u ? BIRRIA_OVERRUN_BACKLOG_UNITS
                                            : BIRRIA_OVERRUN_BACKLOG_UNITS / 2u;
    return backlog +
           ((uint64_t)BIRRIA_OVERRUN_DEAD_NS * rate_hz + 500000000ull) / 1000000000ull;
}

/**
 * Wall-clock estimate of the samples to skip across a device gap: the next
 * callback brings @p delivered fresh samples and @p elapsed_ns is the wall
 * time since the end of the last callback before the gap; skip
 * round(elapsed * rate) - delivered, never negative. Only meaningful when the
 * callbacks are near real time. Across a local overrun they are not: the
 * library's host queue (up to ~100 ms) usually already holds the post-gap
 * data, so elapsed is ~0.2 ms and this estimate misses the ~0.77 ms lost
 * (use birria_overrun_loss() there). It is right for full acquisition
 * restarts (tens of ms, queue torn down) and for faults of unknown length.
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

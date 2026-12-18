/**
 * @file dsp/edr_detect.h
 * @brief Classify the payload modulation of a BR/EDR packet: GFSK (BR),
 *        pi/4-DQPSK (EDR 2M) or 8DPSK (EDR 3M), or DPSK of either rate.
 *
 * An EDR packet keeps the GFSK access code and header; after the header
 * comes a guard (4.75-5.25 us), then a DPSK reference symbol, a 10-symbol
 * DPSK sync sequence and the payload, all at 1 Msym/s (Core Vol 2 Part B
 * 6.6/6.7). The 4-bit header TYPE cannot tell the two apart (0xB is DH3 or
 * 3-DH3 depending on the LMP ptt bit), so the PHY is read off the signal.
 *
 * Input is the channel stream (2 samples/symbol) starting at the end of the
 * header. The classifier skips guard + sync and takes symbol-spaced phase
 * differences d over the payload (no timing recovery: four quarter-symbol
 * phases are tried and the one with the flattest envelope, i.e. nearest
 * the DPSK symbol centres, wins). With the carrier-offset invariant moments
 * m_k = |mean(e^{j*k*d})| and the fraction "wide" of steps outside the
 * +/-100 degree arc holding most of them:
 *
 *  - GFSK  : d is +/-pi*h (h ~ 0.28-0.35) around the offset: few wide
 *            steps, m1 large.
 *  - DQPSK : d in {+/-pi/4, +/-3pi/4}: wide >= ~1/4, m1 ~ 0, m4 ~ 1.
 *  - 8DPSK : d in {k*pi/4}:            wide >= ~3/8, m1 ~ m4 ~ 0, m8 high.
 *
 * BR vs EDR is reliable; the rate is not always: a 2M payload distorted by
 * the 1 MHz channel filter (large carrier offset) loses its m4 and looks
 * like 8DPSK. Such payloads are reported as RECEIVER_PHY_EDR (rate
 * unknown); the header TYPE gives the rate once it can be decoded (see
 * bredr_phy_for_type()). Noise after a payload-less packet is told apart by
 * power (power_ratio) and envelope spread (env_cv: RRC-shaped DPSK ripples,
 * GFSK is flat, noise is rougher still).
 */
#ifndef EDR_DETECT_H
#define EDR_DETECT_H

#include <complex.h>

#include "phy.h"

#ifdef __cplusplus
extern "C" {
#endif

/** Symbols from the header end to the first payload symbol analysed: guard
 *  (~5) + reference symbol (1) + sync (10) + 2 symbols of timing margin. */
#define EDR_DETECT_SKIP_SYMBOLS 18u

/** Payload symbols analysed at most. */
#define EDR_DETECT_MAX_SYMBOLS 48u

/** Samples the caller should capture from the header end (2 samples/symbol,
 *  plus one leading symbol for the first difference). */
#define EDR_DETECT_CAPTURE_SAMPLES \
    (2u * (EDR_DETECT_SKIP_SYMBOLS + EDR_DETECT_MAX_SYMBOLS + 1u))

/** Payload symbols needed for a verdict. A signal that ends right after the
 *  header (NULL/POLL, always GFSK) reads as BR; a payload that is there but
 *  shorter than this (an empty 3-DH1) reads as UNKNOWN. */
#define EDR_DETECT_MIN_SYMBOLS 10u

typedef struct
{
    /** RECEIVER_PHY_BR, _EDR_2M, _EDR_3M, _EDR (DPSK, rate unknown), or
     *  _UNKNOWN when ambiguous. */
    receiver_phy_t phy;
    float m1, m4, m8;     /**< moments of the chosen sampling phase */
    float wide;           /**< fraction of steps outside the best +/-100 deg
                               arc (+/-80 deg when nsym < 24) */
    float env_cv;         /**< envelope std/mean over the analysed symbols */
    float power_ratio;    /**< their mean power / the access code's */
    unsigned int nsym;    /**< payload symbols analysed */
    edr_payload_presence_t presence;
} edr_detect_result_t;

/**
 * Classify @p n samples starting at the header end (n is normally
 * EDR_DETECT_CAPTURE_SAMPLES; fewer is fine). @p ref_power is the mean
 * |x|^2 of the access code: four symbols in a row below a tenth of it end
 * the packet (the trailer and ramp-down before them are not analysed).
 */
edr_detect_result_t edr_detect_classify(const float complex *x, unsigned int n,
                                        float ref_power);

#ifdef __cplusplus
}
#endif

#endif /* EDR_DETECT_H */

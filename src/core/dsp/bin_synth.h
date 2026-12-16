/**
 * @file dsp/bin_synth.h
 * @brief Rebuild a 3 MHz-wide, 4 Msps stream from three adjacent 1 MHz
 *        channelizer bins (for LE 2M in hybrid sessions).
 *
 * The hybrid channelizer has 1 MHz bins at 2 Msps (firpfbch2, 2x
 * oversampled), too narrow and too slow for a 2 Msym/s LE 2M signal. Each
 * bin is flat (gain 1, same phase as its neighbours) over +/-0.8 MHz of its
 * centre, so the band around bin k is rebuilt from bins k-1, k, k+1:
 * interpolate each by 2 with a Nyquist-4 raised-cosine filter at 4 Msps
 * (rolloff 0.6: flat to 0.2 MHz, zero past 0.8 MHz, and copies shifted by
 * 1 MHz sum to exactly 1), shift bin k+j by j MHz, add. Measured through the
 * real bank: flat within +/-0.05 dB to +/-1.2 MHz, -6 dB at +/-1.5 MHz,
 * spurs <= -49 dBc.
 *
 * At 4 Msps a 1 MHz shift is a multiply by i^n, so the side bins only need
 * filtering as their sum (even output samples) and difference (odd ones).
 * The shift phase follows the absolute frame index (the bins' phase
 * reference), so callers pass it with every block. Output sample n
 * corresponds to input time n - BIN_SYNTH_DELAY (4 Msps samples).
 */
#ifndef BIN_SYNTH_H
#define BIN_SYNTH_H

#include <complex.h>
#include <stdint.h>

#define BIN_SYNTH_SEMI 3u                          /**< filter span, symbols each side */
#define BIN_SYNTH_TAPS (8u * BIN_SYNTH_SEMI + 1u)  /**< 25 at 4 Msps */
#define BIN_SYNTH_HIST (BIN_SYNTH_TAPS / 2u)       /**< input frames kept: 12 */
#define BIN_SYNTH_DELAY (BIN_SYNTH_TAPS / 2u)      /**< group delay, 4 Msps samples */

typedef struct {
    float he[BIN_SYNTH_HIST + 1u];   /* even output phase taps (13) */
    float ho[BIN_SYNTH_HIST];        /* odd output phase taps (12) */
    float complex *c, *s, *d;        /* centre / side sum / side difference,
                                        BIN_SYNTH_HIST history + block */
    float complex *acc[4];           /* per-block filter outputs */
    unsigned int ne;                 /* non-zero even taps (Nyquist-4 zeros skipped) */
    unsigned int e_idx[BIN_SYNTH_HIST + 1u];
    unsigned int cap;                /* block frames the buffers hold */
    uint64_t next_frame;             /* expected next absolute frame */
} bin_synth_t;

/** @p max_frames: largest block (input frames per execute). */
int  bin_synth_init(bin_synth_t *q, unsigned int max_frames);
void bin_synth_free(bin_synth_t *q);
void bin_synth_reset(bin_synth_t *q);

/**
 * @p frames samples of bins k-1 (@p lo), k (@p mid), k+1 (@p hi) from
 * absolute frame @p abs_frame; writes 2 * frames samples to @p y. A gap in
 * abs_frame (dropped block) restarts the filter history. Returns 0, or -1
 * when frames exceeds the capacity.
 */
int bin_synth_execute(bin_synth_t *q, const float complex *lo,
                      const float complex *mid, const float complex *hi,
                      unsigned int frames, uint64_t abs_frame,
                      float complex *y);

#endif /* BIN_SYNTH_H */

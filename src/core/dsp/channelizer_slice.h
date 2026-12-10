/**
 * @file dsp/channelizer_slice.h
 * @brief Thread-free, stateless-between-calls slice processor around one
 *        wideband polyphase bank (channelizer_bank_t).
 *
 * A polyphase analysis bank is FIR + FFT with no feedback, so its output at
 * frame f depends only on the last few frames of input. That lets N workers
 * each process a *different* contiguous slice of the same stream and still
 * produce exactly the samples a single serial bank would: a worker resets
 * its bank, feeds a short run of preceding stream (whole "priming" frames,
 * outputs discarded) to rebuild the filter state, and then emits the
 * slice's frames.
 *
 * Frame grid: the stream (segment) is cut into frames of M2 = M/2 input
 * samples counted from its start. A slice call is handed
 *
 *     S = hist ++ in
 *
 * where `hist` starts on a frame boundary with an EVEN stream frame index
 * (firpfbch2 alternates its commutator every frame, which is exactly the
 * state of a freshly reset bank). The first `prime_frames` frames of S only
 * prime the filter; the next `emit_frames` frames are output. Frames of S
 * past that, and any partial frame, are left for a later slice (they stay in
 * the caller's history, so nothing is lost or reprocessed out of order).
 *
 * The caller (channelizer_service's feeder) chooses emit_frames so every
 * block it hands downstream is a whole multiple of a frame group: the
 * channel processors demodulate block by block and discard a trailing
 * partial symbol, so odd-sized blocks would slip their symbol clock.
 *
 * Premix: when lo_hz differs from the grid-aligned lo_eff_hz the stream is
 * rotated by that residual (the half-channel grid premix the old DDC did).
 * The NCO phase is derived from the absolute radio sample index of hist[0],
 * so the result is identical no matter which worker handles which slice.
 */

#ifndef CHANNELIZER_SLICE_H
#define CHANNELIZER_SLICE_H

#include <complex.h>
#include <stddef.h>
#include <stdint.h>

#include "channelizer_bank.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
    channelizer_bank_t bank;
    unsigned int       hist_frames; /**< minimum priming frames */
    int32_t            shift_hz;    /**< lo_eff - lo (residual premix) */
    double             omega;       /**< rad/sample of the premix NCO */
    nco_crcf           nco;         /**< NULL when shift_hz == 0 */
    float complex     *mix;         /**< premix scratch (hist + slice) */
    size_t             mix_cap;
    float complex     *discard;     /**< M samples: priming output sink */
    float complex     *frame;       /**< M2 samples: straddling-frame staging */
} channelizer_slice_t;

/**
 * Priming frames needed so a slice reproduces a serial bank bit-exactly for a
 * prototype semi-length @p m. Callers add one more frame when needed to make
 * the history start on an even frame index.
 */
unsigned int channelizer_slice_hist_frames(unsigned int m);

/**
 * Plan the priming for a slice that will emit the frames starting at stream
 * frame @p emitted, given that @p seg_pos samples of the segment precede the
 * slice's new data. Chooses the priming frame count (at least hist_frames,
 * +1 when needed so the first primed frame has an even stream index, clamped
 * to what exists) and returns the history length in samples: the priming
 * frames plus everything already received but not yet emitted
 * (seg_pos - emitted * M2). Always <= channelizer_slice_max_hist().
 */
static inline size_t channelizer_slice_plan_hist(unsigned int M2,
                                                 unsigned int hist_frames,
                                                 uint64_t emitted,
                                                 uint64_t seg_pos,
                                                 unsigned int *prime_frames)
{
    uint64_t hp = hist_frames;
    if (((emitted - hp) & 1u) != 0u)
        hp++;
    if (hp > emitted)
        hp = emitted;
    *prime_frames = (unsigned int)hp;
    return (size_t)(seg_pos - (emitted - hp) * M2);
}

/** Upper bound of channelizer_slice_plan_hist() when at most @p group - 1
 *  whole frames plus a partial frame are pending (buffer sizing). */
static inline size_t channelizer_slice_max_hist(unsigned int M2,
                                                unsigned int hist_frames,
                                                unsigned int group)
{
    return ((size_t)hist_frames + 1u + group) * M2;
}

int  channelizer_slice_init(channelizer_slice_t *q,
                            unsigned int sample_rate_hz,
                            uint32_t lo_hz,
                            uint32_t grid_hz,
                            unsigned int m,
                            float as);
void channelizer_slice_destroy(channelizer_slice_t *q);

/**
 * Process one slice (see file comment for the contract).
 *
 * @param hist         history samples (may be NULL when hist_n == 0)
 * @param hist_n       history length (frame-aligned start)
 * @param in           the slice's new samples
 * @param n            count of new samples
 * @param hist_base    absolute radio sample index of hist[0] (premix phase)
 * @param prime_frames leading frames of S that only prime the filter
 * @param emit_frames  frames of S (after the priming ones) to output;
 *                     (prime + emit) * M2 must not exceed hist_n + n
 * @param out          frame-major destination, emit_frames * M samples
 * @return 0 on success
 */
int channelizer_slice_execute(channelizer_slice_t *q,
                              const float complex *hist, size_t hist_n,
                              const float complex *in, size_t n,
                              uint64_t hist_base,
                              unsigned int prime_frames,
                              unsigned int emit_frames,
                              float complex *out);

#ifdef __cplusplus
}
#endif

#endif /* CHANNELIZER_SLICE_H */

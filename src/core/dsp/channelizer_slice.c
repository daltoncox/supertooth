/**
 * @file dsp/channelizer_slice.c
 * @brief See channelizer_slice.h.
 */

#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#include "channelizer_slice.h"

#include <math.h>
#include <string.h>

unsigned int channelizer_slice_hist_frames(unsigned int m)
{
    /* The prototype spans 2*M*m taps and a frame advances M/2 samples, so
     * the filter memory is 4*m frames (the last tap is ~0, so 4*m-1 already
     * matches); +2 frames of margin. Verified bit-exact against a serial
     * bank in tests/dsp/test_channelizer_slice. */
    return 4u * m + 2u;
}

int channelizer_slice_init(channelizer_slice_t *q,
                           unsigned int sample_rate_hz,
                           uint32_t lo_hz,
                           uint32_t grid_hz,
                           unsigned int m,
                           float as)
{
    if (!q || sample_rate_hz == 0u || grid_hz == 0u)
        return -1;
    memset(q, 0, sizeof(*q));

    uint32_t lo_eff = channelizer_bank_grid_align(lo_hz, grid_hz);
    if (channelizer_bank_init(&q->bank, sample_rate_hz, lo_eff, grid_hz, m,
                              as) != 0)
        return -1;

    q->hist_frames = channelizer_slice_hist_frames(m);
    q->shift_hz    = (int32_t)lo_eff - (int32_t)lo_hz;
    if (q->shift_hz != 0)
    {
        q->nco = nco_crcf_create(LIQUID_NCO);
        if (!q->nco)
        {
            channelizer_slice_destroy(q);
            return -1;
        }
        /* mix_block_down multiplies by exp(-j*omega*n): a component at the
         * grid-aligned centre (baseband lo_eff - lo) lands on DC. Same
         * convention as the old DDC stage. */
        q->omega = ((double)q->shift_hz / (double)sample_rate_hz) * 2.0 * M_PI;
        nco_crcf_set_frequency(q->nco, (float)q->omega);
    }

    q->discard = (float complex *)calloc(q->bank.M, sizeof(float complex));
    q->frame   = (float complex *)calloc(q->bank.M2, sizeof(float complex));
    if (!q->discard || !q->frame)
    {
        channelizer_slice_destroy(q);
        return -1;
    }
    return 0;
}

void channelizer_slice_destroy(channelizer_slice_t *q)
{
    if (!q)
        return;
    if (q->nco)
        nco_crcf_destroy(q->nco);
    channelizer_bank_destroy(&q->bank);
    free(q->mix);
    free(q->discard);
    free(q->frame);
    memset(q, 0, sizeof(*q));
}

static int slice_reserve_mix(channelizer_slice_t *q, size_t n)
{
    if (q->mix_cap >= n)
        return 0;
    float complex *p =
        (float complex *)realloc(q->mix, n * sizeof(float complex));
    if (!p)
        return -1;
    q->mix     = p;
    q->mix_cap = n;
    return 0;
}

int channelizer_slice_execute(channelizer_slice_t *q,
                              const float complex *hist, size_t hist_n,
                              const float complex *in, size_t n,
                              uint64_t hist_base,
                              unsigned int prime_frames,
                              unsigned int emit_frames,
                              float complex *out)
{
    if (!q || !q->bank.pfb || (!out && emit_frames > 0u) ||
        (!in && n > 0u) || (!hist && hist_n > 0u))
        return -1;

    const unsigned int M  = q->bank.M;
    const unsigned int M2 = q->bank.M2;
    const size_t frames   = (size_t)prime_frames + emit_frames;
    if (frames * M2 > hist_n + n)
        return -1;
    if (emit_frames == 0u)
        return 0;

    /* A fresh bank is exactly the serial bank's state at stream start; the
     * caller guarantees the history begins on an even frame index. */
    channelizer_bank_reset(&q->bank);

    if (q->nco)
    {
        /* Rotate history + slice as one contiguous run so the phase is
         * continuous and a function of the absolute sample index only. */
        size_t need = frames * M2;
        if (slice_reserve_mix(q, hist_n + n) != 0)
            return -1;
        double theta = fmod(q->omega * (double)hist_base, 2.0 * M_PI);
        if (theta < 0.0)
            theta += 2.0 * M_PI;
        nco_crcf_set_phase(q->nco, (float)theta);
        size_t from_hist = hist_n < need ? hist_n : need;
        if (from_hist > 0u)
            nco_crcf_mix_block_down(q->nco, (float complex *)hist, q->mix,
                                    (unsigned int)from_hist);
        if (need > from_hist)
            nco_crcf_mix_block_down(q->nco, (float complex *)in,
                                    &q->mix[from_hist],
                                    (unsigned int)(need - from_hist));
        for (size_t f = 0u; f < prime_frames; f++)
            firpfbch2_crcf_execute(q->bank.pfb, &q->mix[f * M2], q->discard);
        for (size_t j = 0u; j < emit_frames; j++)
            firpfbch2_crcf_execute(q->bank.pfb,
                                   &q->mix[((size_t)prime_frames + j) * M2],
                                   &out[j * M]);
        return 0;
    }

    /* No premix: frames come straight from the history or the new samples;
     * at most one frame straddles the two and is staged contiguously. */
    for (size_t f = 0u; f < frames; f++)
    {
        const size_t off = f * M2;
        const float complex *src;
        if (off + M2 <= hist_n)
            src = &hist[off];
        else if (off >= hist_n)
            src = &in[off - hist_n];
        else
        {
            const size_t part = hist_n - off;
            memcpy(q->frame, &hist[off], part * sizeof(float complex));
            memcpy(&q->frame[part], in, (M2 - part) * sizeof(float complex));
            src = q->frame;
        }
        firpfbch2_crcf_execute(q->bank.pfb, (float complex *)src,
                               f < prime_frames
                                   ? q->discard
                                   : &out[(f - prime_frames) * (size_t)M]);
    }
    return 0;
}

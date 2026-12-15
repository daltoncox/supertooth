/**
 * @file bredr_edr_signal.h
 * @brief Synthetic BR/EDR baseband packets for tests: a GFSK access code +
 *        header, then either a GFSK payload (BR) or guard + DPSK sync +
 *        pi/4-DQPSK / 8DPSK payload (EDR 2M / 3M), pushed through the real
 *        channelizer bank to the 2 Msps channel stream the processors see.
 *
 * Core Vol 2 Part A 3 (GFSK BT=0.5, h 0.28-0.35; DPSK RRC beta=0.4, phase
 * mapping) and Part B 6.6/6.7 (guard 4.75-5.25 us, sync sequence).
 */
#ifndef BREDR_EDR_SIGNAL_H
#define BREDR_EDR_SIGNAL_H

#include <complex.h>
#include <math.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

#include "channelizer_bank.h"
#include "phy.h"
#include "test_util.h"

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

/** Generator rate: 8 samples/symbol (8 Msps), channelized by an M=8 bank. */
#define EDR_SIG_K 8u
#define EDR_SIG_FS (EDR_SIG_K * 1000000u)
/** Channelizer group delay at the 2 Msps output (prototype M*m input
 *  samples = 4*8 = 32 -> 8 output samples). */
#define EDR_SIG_CHAN_DELAY 8u

typedef struct
{
    receiver_phy_t phy;     /**< payload modulation */
    float h;                /**< GFSK modulation index */
    float cfo_hz;           /**< carrier offset */
    float snr_db;           /**< per-sample SNR at the 8 Msps input; >= 99: none */
    float guard_us;         /**< EDR guard length */
    unsigned int payload_symbols;
    uint32_t seed;
} edr_sig_params_t;

static inline float edr_sig_uniform(uint32_t *s)
{
    return (float)(test_lcg_next(s) & 0xFFFFFFu) / 16777216.0f;
}

static inline float edr_sig_gauss(uint32_t *s)
{
    float u1 = edr_sig_uniform(s) + 1e-7f, u2 = edr_sig_uniform(s);
    return sqrtf(-2.0f * logf(u1)) * cosf(2.0f * (float)M_PI * u2);
}

/* GFSK: Gaussian-filtered NRZ frequency, integrated. Appends nbits symbols
 * to out (starting at phase *phase), returns samples written. */
static inline unsigned int edr_sig_gfsk(const uint8_t *bits, unsigned int nbits,
                                        float h, float *phase, float complex *out)
{
    const unsigned int K = EDR_SIG_K;
    const int half = 2 * (int)K; /* +/- 2 symbols */
    const float bt = 0.5f;
    const float sigma = sqrtf(logf(2.0f)) / (2.0f * (float)M_PI * bt) * (float)K;
    float g[4 * EDR_SIG_K + 1];
    float gsum = 0.0f;
    for (int i = -half; i <= half; i++)
    {
        g[i + half] = expf(-(float)(i * i) / (2.0f * sigma * sigma));
        gsum += g[i + half];
    }
    const unsigned int n = nbits * K;
    for (unsigned int t = 0; t < n; t++)
    {
        float f = 0.0f;
        for (int i = -half; i <= half; i++)
        {
            int src = (int)t - i;
            if (src < 0 || src >= (int)n)
                continue;
            f += g[i + half] * (bits[src / (int)K] ? 1.0f : -1.0f);
        }
        f /= gsum;
        *phase += (float)M_PI * h * f / (float)K;
        out[t] = cexpf(I * *phase);
    }
    return n;
}

/* pi/4-DQPSK and 8DPSK phase steps (Gray maps of Core Vol 2 Part A 3.2). */
static inline float edr_sig_dpsk_step(receiver_phy_t phy, uint32_t *s)
{
    static const float q[4] = {1.0f, 3.0f, -1.0f, -3.0f};       /* x pi/4 */
    static const float e[8] = {0, 1, 3, 2, -1, -2, 4, -3};      /* x pi/4 */
    /* Top bits: an LCG's low-order bits repeat with short periods, which
     * gave visibly non-random payloads (biased mean step). */
    unsigned int r = test_lcg_next(s) >> 21; /* state bits 29-31 */
    if (phy == RECEIVER_PHY_EDR_2M)
        return q[r & 3u] * (float)M_PI / 4.0f;
    return e[r & 7u] * (float)M_PI / 4.0f;
}

/* RRC (beta 0.4, +/- 4 symbols) at EDR_SIG_K samples/symbol. */
static inline float edr_sig_rrc(float t /* in symbols */)
{
    const float b = 0.4f;
    if (fabsf(t) < 1e-6f)
        return 1.0f - b + 4.0f * b / (float)M_PI;
    if (fabsf(fabsf(4.0f * b * t) - 1.0f) < 1e-6f)
        return b / sqrtf(2.0f) *
               ((1.0f + 2.0f / (float)M_PI) * sinf((float)M_PI / (4.0f * b)) +
                (1.0f - 2.0f / (float)M_PI) * cosf((float)M_PI / (4.0f * b)));
    float num = sinf((float)M_PI * t * (1.0f - b)) +
                4.0f * b * t * cosf((float)M_PI * t * (1.0f + b));
    float den = (float)M_PI * t * (1.0f - 16.0f * b * b * t * t);
    return num / den;
}

/**
 * Build one packet at 8 Msps: @p lead symbols of silence, the GFSK access
 * code (@p ac_bits, 72) + header (@p hdr_bits, 54), then the payload, then
 * silence. Returns the number of samples written to @p out (caller sizes it
 * with edr_sig_max_samples). *hdr_end_sample receives the 8 Msps index where
 * the header ends.
 */
static inline unsigned int edr_sig_max_samples(unsigned int lead,
                                               unsigned int ac_hdr_bits,
                                               unsigned int payload_symbols)
{
    return (lead + ac_hdr_bits + 6u + 11u + payload_symbols + 2u + 64u) * EDR_SIG_K;
}

static inline unsigned int edr_sig_build(const edr_sig_params_t *p,
                                         unsigned int lead,
                                         const uint8_t *ac_hdr_bits,
                                         unsigned int ac_hdr_nbits,
                                         float complex *out,
                                         unsigned int *hdr_end_sample)
{
    const unsigned int K = EDR_SIG_K;
    uint32_t s = p->seed ? p->seed : 1u;
    unsigned int total = edr_sig_max_samples(lead, ac_hdr_nbits, p->payload_symbols);
    memset(out, 0, total * sizeof(*out));

    float phase = 2.0f * (float)M_PI * edr_sig_uniform(&s);
    unsigned int pos = lead * K;
    unsigned int body_end;

    if (p->phy == RECEIVER_PHY_EDR_2M || p->phy == RECEIVER_PHY_EDR_3M)
    {
        pos += edr_sig_gfsk(ac_hdr_bits, ac_hdr_nbits, p->h, &phase, out + pos);
        *hdr_end_sample = pos;
        /* Guard: unmodulated carrier at the last header phase. */
        unsigned int guard = (unsigned int)lroundf(p->guard_us * (float)K);
        for (unsigned int t = 0; t < guard; t++)
            out[pos + t] = cexpf(I * phase);
        pos += guard;

        /* DPSK: reference symbol, sync, payload, 2 trailer symbols. */
        static const float sync[10] = {3, -3, 3, -3, 3, -3, -3, 3, 3, 3};
        unsigned int nsym = 1u + 10u + p->payload_symbols + 2u;
        float complex *sym = malloc(nsym * sizeof(*sym));
        float ph = phase;
        sym[0] = cexpf(I * ph);
        for (unsigned int k = 1; k < nsym; k++)
        {
            float step;
            if (k <= 10u)
                step = sync[k - 1u] * (float)M_PI / 4.0f;
            else if (k < nsym - 2u)
                step = edr_sig_dpsk_step(p->phy, &s);
            else
                step = p->phy == RECEIVER_PHY_EDR_2M ? (float)M_PI / 4.0f : 0.0f;
            ph += step;
            sym[k] = cexpf(I * ph);
        }
        /* Pulse-shape; normalise the RRC so the symbols' RMS is ~1. The
         * first symbol peaks half a symbol into the DPSK section. */
        const int span = 4 * (int)K;
        float norm = 0.0f;
        for (int i = -span; i <= span; i++)
        {
            float v = edr_sig_rrc((float)i / (float)K);
            norm += v * v;
        }
        norm = 1.0f / sqrtf(norm / (float)K);
        for (unsigned int k = 0; k < nsym; k++)
        {
            int c = (int)pos + (int)(k * K) + (int)K / 2;
            for (int i = -span; i <= span; i++)
            {
                int t = c + i;
                if (t < (int)pos - span || t < 0 || t >= (int)total)
                    continue;
                out[t] += sym[k] * edr_sig_rrc((float)i / (float)K) * norm;
            }
        }
        free(sym);
        body_end = pos + nsym * K;
    }
    else
    {
        unsigned int nb = ac_hdr_nbits + p->payload_symbols;
        uint8_t *bits = malloc(nb);
        memcpy(bits, ac_hdr_bits, ac_hdr_nbits);
        for (unsigned int i = ac_hdr_nbits; i < nb; i++)
            bits[i] = (uint8_t)((test_lcg_next(&s) >> 12) & 1u);
        edr_sig_gfsk(bits, nb, p->h, &phase, out + pos);
        free(bits);
        *hdr_end_sample = pos + ac_hdr_nbits * K;
        body_end = pos + nb * K;
    }
    (void)body_end;

    /* Carrier offset + noise. */
    const float w = 2.0f * (float)M_PI * p->cfo_hz / (float)EDR_SIG_FS;
    const float nsd = p->snr_db >= 99.0f ? 0.0f
                                         : sqrtf(0.5f * powf(10.0f, -p->snr_db / 10.0f));
    for (unsigned int t = 0; t < total; t++)
    {
        out[t] *= cexpf(I * w * (float)t);
        if (nsd > 0.0f)
            out[t] += nsd * (edr_sig_gauss(&s) + I * edr_sig_gauss(&s));
    }
    return total;
}

/** Channelize an 8 Msps stream (signal on the centre bin) to the 2 Msps
 *  channel stream. Returns the output length; *out is malloc'd. */
static inline unsigned int edr_sig_channelize(const float complex *in, unsigned int n,
                                              float complex **out)
{
    channelizer_bank_t b;
    const uint32_t lo = 2441000000u;
    if (channelizer_bank_init(&b, EDR_SIG_FS, lo, CHANNELIZER_BANK_GRID_BR_EDR_HZ,
                              CHANNELIZER_BANK_DEFAULT_M,
                              CHANNELIZER_BANK_DEFAULT_AS) != 0)
        return 0u;
    int bin = channelizer_bank_bin_for_center(b.M, lo, lo, CHANNELIZER_BANK_GRID_BR_EDR_HZ);
    size_t cap = channelizer_bank_max_frames(&b, n) * b.M;
    float complex *frames = malloc(cap * sizeof(*frames));
    unsigned int nf = 0u;
    channelizer_bank_execute(&b, in, n, frames, &nf, NULL);
    *out = malloc((nf ? nf : 1u) * sizeof(**out));
    for (unsigned int f = 0; f < nf; f++)
        (*out)[f] = frames[(size_t)f * b.M + (unsigned int)bin];
    free(frames);
    channelizer_bank_destroy(&b);
    return nf;
}

#endif /* BREDR_EDR_SIGNAL_H */

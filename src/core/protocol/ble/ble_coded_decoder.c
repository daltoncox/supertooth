/**
 * @file ble_coded_decoder.c
 * @brief LE Coded PHY receiver (see ble_coded_decoder.h).
 */

#include "ble_coded_decoder.h"

#include "ble_codec.h"
#include "bt_bits.h"

#include <stdlib.h>
#include <string.h>

/* Preamble cycle '00111100' in transmission order, newest symbol in bit 0. */
#define PRE_64 0x3C3C3C3C3C3C3C3Cull

int ble_coded_decoder_init(ble_coded_decoder_t *d, uint8_t channel_index)
{
    if (!d)
        return -1;
    memset(d, 0, sizeof(*d));
    d->channel_index = channel_index;
    d->soft = malloc(BLE_CODED_MAX_SYMBOLS * sizeof(*d->soft));
    d->survivors = malloc(BLE_CODED_BLOCK2_MAX_BITS);
    if (!d->soft || !d->survivors)
    {
        ble_coded_decoder_free(d);
        return -1;
    }
    d->state = BLE_CODED_SEARCH;
    return 0;
}

void ble_coded_decoder_free(ble_coded_decoder_t *d)
{
    if (!d)
        return;
    free(d->soft);
    free(d->survivors);
    d->soft = NULL;
    d->survivors = NULL;
}

void ble_coded_viterbi(const float *llr, unsigned int nbits, bool terminated,
                       uint8_t *survivors, uint8_t *bits)
{
    /* State s = b[n-1] | b[n-2] << 1 | b[n-3] << 2; input b moves it to
     * (b | s << 1) & 7 and sends a0 = b^s0^s1^s2, a1 = b^s1^s2. */
    float pm[8];
    pm[0] = 0.0f;
    for (unsigned int k = 1u; k < 8u; k++)
        pm[k] = -1e30f;

    for (unsigned int t = 0u; t < nbits; t++)
    {
        const float l0 = llr[2u * t], l1 = llr[2u * t + 1u];
        float npm[8];
        uint8_t dec = 0u;
        for (unsigned int ns = 0u; ns < 8u; ns++)
        {
            const unsigned int b = ns & 1u;
            float best = 0.0f;
            unsigned int choice = 0u;
            for (unsigned int x = 0u; x < 2u; x++)
            {
                const unsigned int s = (ns >> 1u) | (x << 2u);
                const unsigned int s0 = s & 1u, s1 = (s >> 1u) & 1u,
                                   s2 = (s >> 2u) & 1u;
                const unsigned int a0 = b ^ s0 ^ s1 ^ s2, a1 = b ^ s1 ^ s2;
                const float m = pm[s] + (a0 ? l0 : -l0) + (a1 ? l1 : -l1);
                if (x == 0u || m > best)
                {
                    best = m;
                    choice = x;
                }
            }
            npm[ns] = best;
            dec |= (uint8_t)(choice << ns);
        }
        survivors[t] = dec;
        memcpy(pm, npm, sizeof(pm));
    }

    unsigned int st = 0u;
    if (!terminated)
        for (unsigned int k = 1u; k < 8u; k++)
            if (pm[k] > pm[st])
                st = k;
    for (unsigned int t = nbits; t-- > 0u;)
    {
        bits[t] = (uint8_t)(st & 1u);
        const unsigned int x = (survivors[t] >> st) & 1u;
        st = (st >> 1u) | (x << 2u);
    }
}

/* Coded-bit LLRs for @p nbits info bits from @p sym at coding @p S. S=8
 * sends 1 as 1100 and 0 as 0011, so L = s0 + s1 - s2 - s3 (frequency
 * offset cancels); S=2 sends the coded bit itself. */
static void demap(const float *sym, unsigned int nbits, unsigned int S,
                  float *llr)
{
    const unsigned int ncoded = 2u * nbits;
    if (S == 8u)
        for (unsigned int i = 0u; i < ncoded; i++)
        {
            const float *p = &sym[4u * i];
            llr[i] = p[0] + p[1] - p[2] - p[3];
        }
    else
        memcpy(llr, sym, ncoded * sizeof(*llr));
}

/* Back to SEARCH, forgetting the symbol history: it holds the candidate's
 * own preamble, which would re-match a few symbols later, misaligned. */
static void reset(ble_coded_decoder_t *d)
{
    d->state = BLE_CODED_SEARCH;
    d->hard = 0u;
    d->nsoft = 0u;
    d->need = 0u;
}

static uint32_t bits_le32(const uint8_t *bits)
{
    uint32_t v = 0u;
    for (unsigned int i = 0u; i < 32u; i++)
        v |= (uint32_t)bits[i] << i;
    return v;
}

static void pack_bytes(const uint8_t *bits, unsigned int nbytes, uint8_t *out)
{
    for (unsigned int i = 0u; i < nbytes; i++)
    {
        uint8_t v = 0u;
        for (unsigned int k = 0u; k < 8u; k++)
            v |= (uint8_t)(bits[8u * i + k] << k);
        out[i] = v;
    }
}

/* How well the decoded @p bits explain @p llr: re-encode them and correlate
 * with the received coded-bit LLRs. Returns the correlation normalised to
 * [-1, 1]; *raw_out (optional) gets it unnormalised. */
static float path_quality(const float *llr, const uint8_t *bits,
                          unsigned int nbits, float *raw_out)
{
    unsigned int r1 = 0u, r2 = 0u, r3 = 0u;
    float agree = 0.0f, mag = 0.0f;
    for (unsigned int i = 0u; i < nbits; i++)
    {
        const unsigned int b = bits[i];
        const unsigned int a0 = b ^ r1 ^ r2 ^ r3, a1 = b ^ r2 ^ r3;
        const float l0 = llr[2u * i], l1 = llr[2u * i + 1u];
        agree += (a0 ? l0 : -l0) + (a1 ? l1 : -l1);
        mag += (l0 < 0.0f ? -l0 : l0) + (l1 < 0.0f ? -l1 : l1);
        r3 = r2;
        r2 = r1;
        r1 = b;
    }
    if (raw_out)
        *raw_out = agree;
    return mag > 0.0f ? agree / mag : 0.0f;
}

/* Soft correlation of one 8-symbol cycle with the preamble '00111100'. */
static float cycle_pre_corr(const float *c)
{
    return -c[0] - c[1] + c[2] + c[3] + c[4] + c[5] - c[6] - c[7];
}

/* Soft correlation of the last 64 symbols with the preamble pattern,
 * normalised by their magnitude. */
static float preamble_corr(const ble_coded_decoder_t *d)
{
    float corr = 0.0f, mag = 0.0f;
    for (unsigned int age = 0u; age < 64u; age++)
    {
        const float v = d->ring[(d->ring_pos - 1u - age) & 63u];
        corr += ((PRE_64 >> age) & 1u) ? v : -v;
        mag += v < 0.0f ? -v : v;
    }
    return mag > 0.0f ? corr / mag : 0.0f;
}

/* Block 1 at every candidate start k (the first BLE_CODED_ALIGN_CYCLES + 1
 * cycle boundaries after the match), each scored as a whole hypothesis: cycles before k as preamble plus block 1's Viterbi
 * agreement, both soft correlations. (Block 1 alone cannot tell: one cycle
 * early, the preamble cycle demaps to the coded pair (0,1) and the rest of
 * the window is still a near-perfect codeword.) The winner is shifted to
 * soft[0]. Returns false to drop the candidate. */
static bool align_block1(ble_coded_decoder_t *d)
{
    const unsigned int hi = BLE_CODED_ALIGN_CYCLES;
    float best_score = 0.0f, best_q = -2.0f, pre = 0.0f;
    unsigned int best_k = 0u;
    for (unsigned int k = 0u; k <= hi; k++)
    {
        if (k > 0u)
            pre += cycle_pre_corr(&d->soft[8u * (k - 1u)]);
        demap(&d->soft[8u * k], BLE_CODED_BLOCK1_BITS, 8u, d->llr);
        ble_coded_viterbi(d->llr, BLE_CODED_BLOCK1_BITS, true, d->survivors,
                          d->bits);
        float raw = 0.0f;
        const float q = path_quality(d->llr, d->bits, BLE_CODED_BLOCK1_BITS,
                                     &raw);
        if (k == 0u || pre + raw > best_score)
        {
            best_score = pre + raw;
            best_q = q;
            best_k = k;
        }
    }
    if (best_q < BLE_CODED_BLOCK1_MIN_QUALITY)
        return false;
    const unsigned int shift = 8u * best_k;
    memmove(d->soft, &d->soft[shift], (d->nsoft - shift) * sizeof(*d->soft));
    d->nsoft -= shift;
    return true;
}

/* FEC block 1 at soft[0]: AA + CI. Returns false to drop the candidate. */
static bool decode_block1(ble_coded_decoder_t *d)
{
    demap(d->soft, BLE_CODED_BLOCK1_BITS, 8u, d->llr);
    ble_coded_viterbi(d->llr, BLE_CODED_BLOCK1_BITS, true, d->survivors,
                      d->bits);
    d->access_address = bits_le32(d->bits);
    const unsigned int ci = d->bits[32] | (d->bits[33] << 1u);
    if (ci > 1u)
        return false;   /* RFU coding indicator */
    d->s = ci == 0u ? 8u : 2u;
    return d->access_address == BLE_ADVERTISING_AA ||
           ble_data_aa_plausible(d->access_address);
}

/* Enough of block 2 for the PDU header: read its length. */
static bool decode_header(ble_coded_decoder_t *d)
{
    const float *sym = &d->soft[BLE_CODED_BLOCK1_SYMBOLS];
    demap(sym, BLE_CODED_HDR_PROBE_BITS, d->s, d->llr);
    ble_coded_viterbi(d->llr, BLE_CODED_HDR_PROBE_BITS, false, d->survivors,
                      d->bits);
    uint8_t header[2];
    pack_bytes(d->bits, 2u, header);
    ble_dewhiten(header, 2u, d->channel_index);
    if (d->access_address != BLE_ADVERTISING_AA &&
        ((header[0] & BLE_DATA_HDR_LLID_MASK) == 0u ||
         (header[0] & BLE_DATA_HDR_RFU_MASK) != 0u))
        return false;
    const unsigned int len = ble_payload_length_from_header(header);
    d->block2_bits = (2u + len + BLE_CRC_BYTES) * 8u + 3u;
    return true;
}

static void emit(ble_coded_decoder_t *d)
{
    const float *sym = &d->soft[BLE_CODED_BLOCK1_SYMBOLS];
    demap(sym, d->block2_bits, d->s, d->llr);
    ble_coded_viterbi(d->llr, d->block2_bits, true, d->survivors, d->bits);
    if (d->pending_count >= BLE_CODED_FRAME_QUEUE)
        return;

    const unsigned int nbytes = (d->block2_bits - 3u) / 8u;
    ble_frame_t *f = &d->pending[d->pending_count++];
    memset(f, 0, sizeof(*f));
    pack_bytes(d->bits, nbytes, f->raw_pdu);
    f->raw_pdu_bytes = (uint16_t)nbytes;
    f->phy = d->s == 8u ? RECEIVER_PHY_LE_CODED_S8 : RECEIVER_PHY_LE_CODED_S2;
    f->access_address = d->access_address;
    f->kind = d->access_address == BLE_ADVERTISING_AA ? BLE_FRAME_ADVERTISING
                                                      : BLE_FRAME_DATA;
    f->crc_init = f->kind == BLE_FRAME_ADVERTISING ? BLE_CRC_INIT_ADV : 0u;
}

ble_status_t ble_coded_decoder_push(ble_coded_decoder_t *d, float soft)
{
    if (!d || !d->soft)
        return BLE_ERROR;

    d->hard = (d->hard << 1u) | (soft > 0.0f ? 1u : 0u);
    ble_status_t r = BLE_COLLECTING;

    switch (d->state)
    {
    case BLE_CODED_SEARCH:
        r = BLE_SEARCHING;
        d->ring[d->ring_pos++ & 63u] = soft;
        if ((unsigned int)__builtin_popcountll(d->hard ^ PRE_64) <=
                BLE_CODED_PRE_MAX_ERRORS &&
            preamble_corr(d) >= BLE_CODED_PRE_MIN_CORR)
        {
            d->state = BLE_CODED_ALIGN;
            d->nsoft = 0u;
            d->need = 8u * BLE_CODED_ALIGN_CYCLES + BLE_CODED_BLOCK1_SYMBOLS;
            r = BLE_COLLECTING;
        }
        break;

    case BLE_CODED_ALIGN:
    case BLE_CODED_HEADER:
    case BLE_CODED_BLOCK2:
        d->soft[d->nsoft++] = soft;
        while (d->state != BLE_CODED_SEARCH && d->nsoft >= d->need)
        {
            if (d->state == BLE_CODED_ALIGN)
            {
                if (!align_block1(d) || !decode_block1(d))
                {
                    reset(d);
                    break;
                }
                d->state = BLE_CODED_HEADER;
                d->need = BLE_CODED_BLOCK1_SYMBOLS +
                          BLE_CODED_HDR_PROBE_BITS * d->s;
            }
            else if (d->state == BLE_CODED_HEADER)
            {
                if (!decode_header(d))
                {
                    reset(d);
                    break;
                }
                d->state = BLE_CODED_BLOCK2;
                d->need = BLE_CODED_BLOCK1_SYMBOLS + d->block2_bits * d->s;
            }
            else
            {
                emit(d);
                reset(d);
            }
        }
        break;
    }
    return d->pending_count > 0u ? BLE_VALID_PACKET : r;
}

int ble_coded_decoder_get_frame(ble_coded_decoder_t *d, ble_frame_t *out)
{
    if (!d || !out || d->pending_count == 0u)
        return -1;
    *out = d->pending[0];
    memmove(&d->pending[0], &d->pending[1],
            (size_t)(d->pending_count - 1u) * sizeof(d->pending[0]));
    d->pending_count--;
    return 0;
}

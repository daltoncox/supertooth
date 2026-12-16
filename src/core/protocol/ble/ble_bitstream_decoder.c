/**
 * @file ble_bitstream_decoder.c
 * @brief BLE PHY-layer bitstream decessor implementation.
 *
 * See ble_bitstream_decoder.h for the public API and design notes.
 */

#include "ble_bitstream_decoder.h"

#include "ble_codec.h"
#include "bt_bits.h"

#include <string.h>

#define BLE_PREAMBLE_PATTERN_1 0x55u
#define BLE_PREAMBLE_PATTERN_2 0xAAu
#define BLE_HEADER_BITS 16u
/* Candidate layout: preamble (8 bits on LE 1M, 16 on LE 2M) at bit 0, the
 * access address after it, then the PDU (byte-aligned). */
#define PRE_BITS(dec) ((unsigned int)(dec)->pre_bits)
#define AA_END_BITS(dec) (PRE_BITS(dec) + BLE_AA_BITS)
#define PDU_BYTE(dec) (AA_END_BITS(dec) / 8u)
#define CAND_MAX_BITS(dec) \
    (AA_END_BITS(dec) + (BLE_PDU_MAX_BYTES + BLE_CRC_BYTES) * 8u)

/* ---------------------------------------------------------------------------
 * Candidate buffer bit helpers (LSB-first air order)
 * ---------------------------------------------------------------------------*/

/* Extract the 8-bit value at bit offset @p from (LSB-first air order).
 * Byte-wise: the bits live in at most two adjacent bytes. */
static uint8_t ble_window8(const uint8_t *buf, unsigned int from)
{
    unsigned int q = from / 8u, r = from % 8u;
    if (r == 0u)
        return buf[q];
    return (uint8_t)((buf[q] >> r) | (buf[q + 1u] << (8u - r)));
}

/* Discard the first @p k bits of the candidate buffer. Byte-wise shift;
 * keeps the invariant that every bit at or past cand_bits is zero. */
static void ble_shift_bits(ble_bitstream_decoder_t *dec, unsigned int k)
{
    if (k == 0u)
        return;
    const unsigned int old_bytes = (dec->cand_bits + 7u) / 8u;
    if (k >= dec->cand_bits)
    {
        memset(dec->cand, 0, old_bytes);
        dec->cand_bits = 0u;
        return;
    }

    const unsigned int remaining = dec->cand_bits - k;
    const unsigned int new_bytes = (remaining + 7u) / 8u;
    const unsigned int q = k / 8u, r = k % 8u;
    uint8_t *c = dec->cand;

    if (r == 0u)
        memmove(c, &c[q], new_bytes);
    else
        for (unsigned int j = 0u; j < new_bytes; j++)
        {
            /* Source bytes past old_bytes are zero by the invariant (and
             * inside the array: q + j + 1 <= old_bytes). */
            uint8_t hi = (q + j + 1u < old_bytes) ? c[q + j + 1u] : 0u;
            c[j] = (uint8_t)((c[q + j] >> r) | (hi << (8u - r)));
        }

    /* Clear the tail: partial last byte above `remaining`, then the rest. */
    if (remaining % 8u)
        c[new_bytes - 1u] &= (uint8_t)((1u << (remaining % 8u)) - 1u);
    if (old_bytes > new_bytes)
        memset(&c[new_bytes], 0, old_bytes - new_bytes);
    dec->cand_bits = remaining;
}

/* True when the preamble-length window at bit @p i is a preamble: 0x55
 * or 0xAA, repeated over both octets on LE 2M. */
static bool ble_is_preamble_at(const ble_bitstream_decoder_t *dec,
                               unsigned int i)
{
    uint8_t w = ble_window8(dec->cand, i);
    if (w != BLE_PREAMBLE_PATTERN_1 && w != BLE_PREAMBLE_PATTERN_2)
        return false;
    return dec->pre_bits == 8u || ble_window8(dec->cand, i + 8u) == w;
}

/* First preamble at any bit offset >= @p from, or -1. */
static int ble_find_next_preamble(const ble_bitstream_decoder_t *dec,
                                  unsigned int from)
{
    if (dec->cand_bits < PRE_BITS(dec))
        return -1;

    for (unsigned int i = from; i + PRE_BITS(dec) <= dec->cand_bits; i++)
        if (ble_is_preamble_at(dec, i))
            return (int)i;
    return -1;
}

/* ---------------------------------------------------------------------------
 * State transitions
 * ---------------------------------------------------------------------------*/

/* Go back to SEARCH keeping only the last few buffered bits: they may be
 * the start of a preamble that completes with future bits. */
static void ble_restart_search(ble_bitstream_decoder_t *dec)
{
    unsigned int keep =
        (dec->cand_bits > (PRE_BITS(dec) - 1u)) ? (PRE_BITS(dec) - 1u)
                                                     : dec->cand_bits;
    ble_shift_bits(dec, dec->cand_bits - keep);
    dec->state = BLE_DEC_SEARCH;
    dec->header_decoded = false;
    dec->pdu_target_bits = 0u;
}

/* Start a new candidate at the preamble @p k bits into the buffer, or go
 * back to SEARCH when @p k < 0. */
static void ble_start_candidate_at(ble_bitstream_decoder_t *dec, int k)
{
    if (k < 0)
    {
        ble_restart_search(dec);
        return;
    }
    ble_shift_bits(dec, (unsigned int)k);
    dec->detected_preamble = dec->cand[0];
    dec->state = BLE_DEC_COLLECT_AA;
    dec->header_decoded = false;
    dec->pdu_target_bits = 0u;
}

/* Reject the current candidate: drop only the bits up to the next preamble
 * inside it, then resume there (never trusting the declared length). */
static void ble_reject_and_rescan(ble_bitstream_decoder_t *dec)
{
    ble_start_candidate_at(dec, ble_find_next_preamble(dec, 1u));
}

/* A candidate was fully consumed (emitted): discard its bits and scan the
 * remainder for the next candidate preamble. */
static void ble_finish_candidate(ble_bitstream_decoder_t *dec)
{
    ble_shift_bits(dec, AA_END_BITS(dec) + dec->pdu_target_bits);
    ble_start_candidate_at(dec, ble_find_next_preamble(dec, 0u));
}

/* Stateless spec-conformance pre-filters (pure functions of the candidate
 * bits: no shared store, no back-query, forward-only). Rejects rescan from
 * the next preamble inside the buffered candidate, never dropping bits. */

/* Preamble/AA-LSB correlation (Core Vol 6 2.1.1): the preamble's last
 * air bit is the complement of the AA's first air bit, guaranteeing an
 * edge into the access address — 0xAA (ends in 1) iff AA bit0 is 0,
 * 0x55 (ends in 0) iff AA bit0 is 1. */
static bool ble_preamble_matches_aa(uint8_t preamble, uint32_t aa)
{
    uint8_t expected =
        (aa & 1u) ? BLE_PREAMBLE_PATTERN_1 : BLE_PREAMBLE_PATTERN_2;
    return preamble == expected;
}

/* Longest run of identical bits in @p aa (LSB-first air order). */
static unsigned int ble_aa_max_run(uint32_t aa)
{
    unsigned int best = 1u, cur = 1u;
    for (unsigned int i = 1u; i < 32u; i++)
    {
        if (((aa >> i) & 1u) == ((aa >> (i - 1u)) & 1u))
        {
            cur++;
            if (cur > best)
                best = cur;
        }
        else
            cur = 1u;
    }
    return best;
}

/* Data AA structural rules (Core Vol 6 Part B 2.1.2) every conforming
 * controller follows: no more than six consecutive zeros or ones, not the
 * advertising AA nor one bit away from it, not four equal octets, no more
 * than 24 transitions, and at least two transitions in the six MSBs. Each
 * rule also cuts the junk rate random bits produce. */
bool ble_data_aa_plausible(uint32_t aa)
{
    if (ble_aa_max_run(aa) > 6u)
        return false;
    uint32_t adv_diff = aa ^ BLE_ADVERTISING_AA;
    if ((adv_diff & (adv_diff - 1u)) == 0u)   /* 0 or 1 bit differs */
        return false;
    uint32_t b0 = aa & 0xFFu;
    if (((aa >> 8u) & 0xFFu) == b0 && ((aa >> 16u) & 0xFFu) == b0 &&
        (aa >> 24u) == b0)
        return false;
    uint32_t edges = aa ^ (aa >> 1u);         /* bit i: bit i != bit i+1 */
    if (__builtin_popcount(edges & 0x7FFFFFFFu) > 24)
        return false;
    if (__builtin_popcount(edges & 0x7C000000u) < 2)  /* pairs in bits 31..26 */
        return false;
    return true;
}

/* Dewhitened LL header plausibility for the classified kind. Data: LLID 00
 * is reserved and RFU bits 7:5 must be zero. Advertising headers are left
 * unfiltered (junk adv frames stay visible for diagnostics). */
static bool ble_data_header_plausible(const uint8_t header[2])
{
    return (header[0] & BLE_DATA_HDR_LLID_MASK) != 0u &&
           (header[0] & BLE_DATA_HDR_RFU_MASK) == 0u;
}

/* Classify the candidate by its access address and apply the AA checks;
 * a rejected candidate is rescanned in place. */
static void ble_classify(ble_bitstream_decoder_t *dec)
{
    dec->access_address = bt_le32(&dec->cand[PRE_BITS(dec) / 8u]);

    if (!ble_preamble_matches_aa(dec->detected_preamble,
                                 dec->access_address))
    {
        ble_reject_and_rescan(dec);
        return;
    }

    /* Classification is purely on the access address, regardless of
     * channel: the advertising AA always takes the advertising path,
     * anything else is a data candidate. Advertising PDUs showing up on a
     * data channel are interesting (a genuine bug somewhere, or a misread
     * worth diagnosing) and must stay visible rather than being masked. */
    dec->is_data_candidate = dec->access_address != BLE_ADVERTISING_AA;

    if (dec->is_data_candidate &&
        !ble_data_aa_plausible(dec->access_address))
    {
        ble_reject_and_rescan(dec);
        return;
    }

    dec->state = BLE_DEC_COLLECT_PDU;
    dec->aa_end_bit = dec->bits_in - (dec->cand_bits - AA_END_BITS(dec));
}

/* ---------------------------------------------------------------------------
 * Frame completion
 * ---------------------------------------------------------------------------*/

/* Queue the completed candidate as a raw (still-whitened) frame. Neither
 * kind is CRC-gated here: the registry owns CRC gating and CRCInit recovery
 * for data frames (as the BR/EDR registry does), and ble_decode_frame()
 * checks advertising CRCs. A single push_bit may complete several frames
 * (a real packet recovered from inside a false candidate), so frames are
 * queued for ble_bitstream_decoder_get_frame(); overflow drops the frame. */
static void ble_emit_frame(ble_bitstream_decoder_t *dec)
{
    if (dec->pending_count >= BLE_DEC_FRAME_QUEUE)
        return;

    unsigned int frame_bytes = dec->pdu_target_bits / 8u;
    ble_frame_t *f = &dec->pending[dec->pending_count++];
    memset(f, 0, sizeof(*f));
    memcpy(f->raw_pdu, &dec->cand[PDU_BYTE(dec)], frame_bytes);
    f->phy = dec->phy;
    f->kind = dec->is_data_candidate ? BLE_FRAME_DATA : BLE_FRAME_ADVERTISING;
    f->preamble = dec->detected_preamble;
    f->access_address = dec->access_address;
    f->crc_init = dec->is_data_candidate ? 0u : BLE_CRC_INIT_ADV;
    f->raw_pdu_bytes = (uint16_t)frame_bytes;
    f->aa_end_bit = dec->aa_end_bit;
}

/* ---------------------------------------------------------------------------
 * Drain loop: advance the state machine over buffered bits
 * ---------------------------------------------------------------------------*/

static ble_status_t ble_drain(ble_bitstream_decoder_t *dec)
{
    for (;;)
    {
        if (dec->state == BLE_DEC_SEARCH)
        {
            if (dec->cand_bits < PRE_BITS(dec))
                return BLE_SEARCHING;

            /* Only the newest preamble-length window can be fresh. */
            unsigned int at = dec->cand_bits - PRE_BITS(dec);
            if (ble_is_preamble_at(dec, at))
            {
                /* Keep only the preamble bits as the candidate start. */
                ble_shift_bits(dec, at);
                dec->detected_preamble = dec->cand[0];
                dec->state = BLE_DEC_COLLECT_AA;
                continue;
            }

            /* Not a preamble: drop the oldest bit and wait for more. */
            ble_shift_bits(dec, 1u);
            return BLE_SEARCHING;
        }

        if (dec->state == BLE_DEC_COLLECT_AA)
        {
            if (dec->cand_bits < AA_END_BITS(dec))
                return BLE_COLLECTING;
            ble_classify(dec);
            continue;
        }

        /* BLE_DEC_COLLECT_PDU */
        unsigned int pdu_bits = dec->cand_bits - AA_END_BITS(dec);
        if (!dec->header_decoded)
        {
            if (pdu_bits < BLE_HEADER_BITS)
                return BLE_COLLECTING;

            uint8_t header[2];
            memcpy(header, &dec->cand[PDU_BYTE(dec)], sizeof(header));
            ble_dewhiten(header, sizeof(header), dec->channel_index);
            if (dec->is_data_candidate &&
                !ble_data_header_plausible(header))
            {
                /* Spec-impossible header: rescan, never drop bits. */
                ble_reject_and_rescan(dec);
                continue;
            }
            dec->pdu_target_bits =
                (2u + ble_payload_length_from_header(header) + BLE_CRC_BYTES) * 8u;
            dec->header_decoded = true;
        }
        if (pdu_bits < dec->pdu_target_bits)
            return BLE_COLLECTING;

        ble_emit_frame(dec);
        if (!dec->is_data_candidate)
        {
            ble_finish_candidate(dec);
            continue;
        }

        /* A data candidate may be a false preamble that swallowed the start
         * of a real packet, so rescan from the next preamble inside it
         * rather than skipping its declared length; loop to also emit any
         * candidate the rescan has already buffered. */
        ble_reject_and_rescan(dec);
        if (dec->state == BLE_DEC_SEARCH)
            return BLE_SEARCHING;
        continue;
    }
}

/* ---------------------------------------------------------------------------
 * API
 * ---------------------------------------------------------------------------*/

void ble_bitstream_decoder_init_phy(ble_bitstream_decoder_t *dec,
                                    uint8_t channel_index, receiver_phy_t phy)
{
    if (!dec)
        return;

    memset(dec, 0, sizeof(*dec));
    dec->channel_index = channel_index;
    dec->state = BLE_DEC_SEARCH;
    dec->phy = (phy == RECEIVER_PHY_LE_2M) ? RECEIVER_PHY_LE_2M
                                           : RECEIVER_PHY_LE_1M;
    dec->pre_bits = (dec->phy == RECEIVER_PHY_LE_2M) ? 16u : 8u;
}

void ble_bitstream_decoder_init(ble_bitstream_decoder_t *dec,
                                uint8_t channel_index)
{
    ble_bitstream_decoder_init_phy(dec, channel_index, RECEIVER_PHY_LE_1M);
}

ble_status_t ble_bitstream_decoder_push_bit(ble_bitstream_decoder_t *dec, uint8_t bit)
{
    if (!dec)
        return BLE_ERROR;

    uint8_t b = bit ? 1u : 0u;
    dec->bits_in++;

    /* Fast path for the (overwhelmingly common) idle search: fewer than 8
     * bits are buffered, all in cand[0]. Same result as the generic
     * append + ble_drain() below, without the per-bit buffer shuffling. */
    if (dec->state == BLE_DEC_SEARCH && dec->cand_bits < BLE_PREAMBLE_BITS &&
        dec->pre_bits == BLE_PREAMBLE_BITS)
    {
        ble_status_t r = BLE_SEARCHING;
        unsigned int n = dec->cand_bits;
        if (n < BLE_PREAMBLE_BITS - 1u)
        {
            dec->cand[0] |= (uint8_t)(b << n);
            dec->cand_bits = n + 1u;
        }
        else
        {
            uint8_t w = (uint8_t)(dec->cand[0] | (b << 7u));
            if (w == BLE_PREAMBLE_PATTERN_1 || w == BLE_PREAMBLE_PATTERN_2)
            {
                dec->cand[0] = w;
                dec->cand_bits = BLE_PREAMBLE_BITS;
                dec->detected_preamble = w;
                dec->state = BLE_DEC_COLLECT_AA;
                r = BLE_COLLECTING;
            }
            else
            {
                dec->cand[0] = (uint8_t)(w >> 1u);
                dec->cand_bits = BLE_PREAMBLE_BITS - 1u;
            }
        }
        return dec->pending_count > 0u ? BLE_VALID_PACKET : r;
    }

    /* LE 2M idle search: the same shift register over 16 bits. */
    if (dec->state == BLE_DEC_SEARCH && dec->cand_bits < 16u &&
        dec->pre_bits == 16u)
    {
        ble_status_t r = BLE_SEARCHING;
        unsigned int n = dec->cand_bits;
        uint16_t v = (uint16_t)(dec->cand[0] | (dec->cand[1] << 8u));
        if (n < 15u)
        {
            v |= (uint16_t)(b << n);
            dec->cand_bits = n + 1u;
        }
        else
        {
            uint16_t w = (uint16_t)(v | (b << 15u));
            if (w == 0x5555u || w == 0xAAAAu)
            {
                v = w;
                dec->cand_bits = 16u;
                dec->detected_preamble = (uint8_t)w;
                dec->state = BLE_DEC_COLLECT_AA;
                r = BLE_COLLECTING;
            }
            else
            {
                v = (uint16_t)(w >> 1u);
                dec->cand_bits = 15u;
            }
        }
        dec->cand[0] = (uint8_t)v;
        dec->cand[1] = (uint8_t)(v >> 8u);
        return dec->pending_count > 0u ? BLE_VALID_PACKET : r;
    }

    if (dec->cand_bits >= CAND_MAX_BITS(dec))
    {
        /* Defensive: the buffer cannot fill legitimately (candidates are
         * length-bounded below the capacity). Reject the candidate. */
        ble_restart_search(dec);
        return BLE_ERROR;
    }

    /* Bits at or past cand_bits are always zero, so OR-ing sets the bit. */
    bt_bit_or(dec->cand, dec->cand_bits, b);
    dec->cand_bits++;

    ble_status_t r = ble_drain(dec);
    return dec->pending_count > 0u ? BLE_VALID_PACKET : r;
}

int ble_bitstream_decoder_get_frame(ble_bitstream_decoder_t *dec, ble_frame_t *out)
{
    if (!dec || !out || dec->pending_count == 0u)
        return -1;

    memcpy(out, &dec->pending[0], sizeof(*out));
    memmove(&dec->pending[0], &dec->pending[1],
            (size_t)(dec->pending_count - 1u) * sizeof(ble_frame_t));
    dec->pending_count--;
    return 0;
}

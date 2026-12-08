/**
 * @file ble_bitstream_decoder.c
 * @brief BLE PHY-layer bitstream processor implementation.
 *
 * See ble_bitstream_decoder.h for the public API and design notes.
 */

#include "ble_bitstream_decoder.h"

#include "ble_codec.h"

#include <string.h>

#define BLE_PREAMBLE_PATTERN_1 0x55u
#define BLE_PREAMBLE_PATTERN_2 0xAAu
#define BLE_AA_END_BITS (BLE_PREAMBLE_BITS + BLE_AA_BITS)   /* 40 */
#define BLE_HEADER_BITS 16u

/* ---------------------------------------------------------------------------
 * Candidate buffer bit helpers (LSB-first air order)
 * ---------------------------------------------------------------------------*/

static void ble_set_bit(uint8_t *buf, unsigned int i, uint8_t b)
{
    if (b)
        buf[i / 8u] |= (uint8_t)(1u << (i % 8u));
    else
        buf[i / 8u] &= (uint8_t)~(1u << (i % 8u));
}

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
static void ble_shift_bits(ble_bitstream_decoder_t *proc, unsigned int k)
{
    if (k == 0u)
        return;
    const unsigned int old_bytes = (proc->cand_bits + 7u) / 8u;
    if (k >= proc->cand_bits)
    {
        memset(proc->cand, 0, old_bytes);
        proc->cand_bits = 0u;
        return;
    }

    const unsigned int remaining = proc->cand_bits - k;
    const unsigned int new_bytes = (remaining + 7u) / 8u;
    const unsigned int q = k / 8u, r = k % 8u;
    uint8_t *c = proc->cand;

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
    proc->cand_bits = remaining;
}

/* First preamble (0x55/0xAA) at any bit offset >= @p from, or -1. */
static int ble_find_next_preamble(const ble_bitstream_decoder_t *proc,
                                  unsigned int from)
{
    if (proc->cand_bits < BLE_PREAMBLE_BITS)
        return -1;

    for (unsigned int i = from; i + BLE_PREAMBLE_BITS <= proc->cand_bits; i++)
    {
        uint8_t w = ble_window8(proc->cand, i);
        if (w == BLE_PREAMBLE_PATTERN_1 || w == BLE_PREAMBLE_PATTERN_2)
            return (int)i;
    }
    return -1;
}

/* ---------------------------------------------------------------------------
 * State transitions
 * ---------------------------------------------------------------------------*/

/* Go back to SEARCH keeping only the last few buffered bits: they may be
 * the start of a preamble that completes with future bits. */
static void ble_restart_search(ble_bitstream_decoder_t *proc)
{
    unsigned int keep =
        (proc->cand_bits > (BLE_PREAMBLE_BITS - 1u)) ? (BLE_PREAMBLE_BITS - 1u)
                                                     : proc->cand_bits;
    ble_shift_bits(proc, proc->cand_bits - keep);
    proc->state = BLE_DEC_SEARCH;
    proc->header_decoded = 0;
    proc->pdu_target_bits = 0u;
}

/* CRC gate failed: reject only the bits up to the next preamble found
 * inside the buffered candidate, then resume there. */
static void ble_reject_and_rescan(ble_bitstream_decoder_t *proc)
{
    int k = ble_find_next_preamble(proc, 1u);
    if (k < 0)
    {
        ble_restart_search(proc);
        return;
    }

    ble_shift_bits(proc, (unsigned int)k);
    proc->detected_preamble = proc->cand[0];
    proc->state = BLE_DEC_COLLECT_AA;
    proc->header_decoded = 0;
    proc->pdu_target_bits = 0u;
}

/* A candidate was fully consumed (emitted): discard its bits and scan the
 * remainder for the next candidate preamble. */
static void ble_finish_candidate(ble_bitstream_decoder_t *proc)
{
    unsigned int consumed = BLE_AA_END_BITS + proc->pdu_target_bits;
    ble_shift_bits(proc, consumed);

    int k = ble_find_next_preamble(proc, 0u);
    if (k < 0)
    {
        ble_restart_search(proc);
        return;
    }

    ble_shift_bits(proc, (unsigned int)k);
    proc->detected_preamble = proc->cand[0];
    proc->state = BLE_DEC_COLLECT_AA;
    proc->header_decoded = 0;
    proc->pdu_target_bits = 0u;
}

/* Stateless spec-conformance pre-filters (pure functions of the candidate
 * bits: no shared store, no back-query, forward-only). Rejects rescan from
 * the next preamble inside the buffered candidate, never dropping bits. */

/* Preamble/AA-LSB correlation (Core Vol 6 2.1.1): the preamble's last
 * air bit is the complement of the AA's first air bit, guaranteeing an
 * edge into the access address — 0xAA (ends in 1) iff AA bit0 is 0,
 * 0x55 (ends in 0) iff AA bit0 is 1. */
static int ble_preamble_matches_aa(uint8_t preamble, uint32_t aa)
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

/* Data AA structural rules (Core Vol 6 2.1.2): never all-zero/all-one and
 * never more than six consecutive zeros or ones. */
static int ble_data_aa_plausible(uint32_t aa)
{
    if (aa == 0u || aa == 0xFFFFFFFFu)
        return 0;
    if (ble_aa_max_run(aa) > 6u)
        return 0;
    return 1;
}

/* Dewhitened LL header plausibility for the classified kind. Data: LLID 00
 * is reserved and RFU bits 7:5 must be zero. Advertising headers are left
 * unfiltered (junk adv frames stay visible for diagnostics). */
static int ble_data_header_plausible(const uint8_t header[2])
{
    if ((header[0] & 0x03u) == 0u)
        return 0;
    if (header[0] & 0xE0u)
        return 0;
    return 1;
}

/* Returns 1 when the candidate survives local checks, 0 when it was
 * rejected (rescan already performed). */
static int ble_classify(ble_bitstream_decoder_t *proc)
{
    proc->access_address =
        (uint32_t)proc->cand[1] | ((uint32_t)proc->cand[2] << 8u) |
        ((uint32_t)proc->cand[3] << 16u) | ((uint32_t)proc->cand[4] << 24u);

    if (!ble_preamble_matches_aa(proc->detected_preamble,
                                 proc->access_address))
    {
        ble_reject_and_rescan(proc);
        return 0;
    }

    /* Classification is purely on the access address, regardless of
     * channel: the advertising AA always takes the advertising path,
     * anything else is a data candidate. Advertising PDUs showing up on a
     * data channel are interesting (a genuine bug somewhere, or a misread
     * worth diagnosing) and must stay visible rather than being masked. */
    proc->is_data_candidate =
        (proc->access_address != BLE_ADVERTISING_AA) ? 1 : 0;

    if (proc->is_data_candidate &&
        !ble_data_aa_plausible(proc->access_address))
    {
        ble_reject_and_rescan(proc);
        return 0;
    }

    proc->state = BLE_DEC_COLLECT_PDU;
    return 1;
}

/* ---------------------------------------------------------------------------
 * Frame completion
 * ---------------------------------------------------------------------------*/

/* Queue a fully-assembled frame for the consumer. The decoder may emit
 * several frames from a single push_bit (a real packet recovered from inside
 * a rejected false candidate), so emission is buffered and drained by
 * ble_bitstream_decoder_get_frame(). */
static void ble_dec_emit(ble_bitstream_decoder_t *proc)
{
    if (proc->pending_count < BLE_DEC_FRAME_QUEUE)
    {
        memcpy(&proc->pending[proc->pending_count], &proc->last_frame,
               sizeof(ble_frame_t));
        proc->pending_count++;
    }
    memset(&proc->last_frame, 0, sizeof(proc->last_frame));
    proc->frame_ready = 0;
}

static void ble_complete_adv_frame(ble_bitstream_decoder_t *proc)
{
    unsigned int frame_bytes = proc->pdu_target_bits / 8u;

    memcpy(proc->last_frame.raw_pdu, &proc->cand[5], frame_bytes);
    proc->last_frame.phy = RECEIVER_PHY_LE_1M;
    proc->last_frame.kind = BLE_FRAME_ADVERTISING;
    proc->last_frame.preamble = proc->detected_preamble;
    proc->last_frame.access_address = proc->access_address;
    proc->last_frame.crc_init = BLE_CRC_INIT_ADV;
    proc->last_frame.crc_ok = 0u;   /* computed by the codec, as before */
    proc->last_frame.raw_pdu_bytes = (uint16_t)frame_bytes;
    proc->frame_ready = 1;

    /* CONNECT_IND handling (seeding a CRCInit candidate, linking the two
     * peers) is the consumer's job: the decoder is a pure framing stage and
     * carries no registry. The collector CRC-checks the CONNECT_IND and
     * seeds the candidate once confirmed. */
    ble_dec_emit(proc);
}

/* Emit a completed data candidate as a raw frame. We deliberately do NOT
 * CRC-gate here: confirming a data packet is the consumer's job (it owns the
 * connection table and CRCInit recovery), exactly as the BR/EDR path leaves
 * packet confirmation to its registry. The emitted frame carries the still-
 * whitened PDU; the consumer dewhitens and gates it. */
static void ble_complete_data_frame(ble_bitstream_decoder_t *proc)
{
    unsigned int frame_bytes = proc->pdu_target_bits / 8u;

    memcpy(proc->last_frame.raw_pdu, &proc->cand[5], frame_bytes);
    proc->last_frame.phy = RECEIVER_PHY_LE_1M;
    proc->last_frame.kind = BLE_FRAME_DATA;
    proc->last_frame.preamble = proc->detected_preamble;
    proc->last_frame.access_address = proc->access_address;
    proc->last_frame.crc_init = 0u;
    proc->last_frame.crc_ok = 0u;   /* stamped by the consumer on accept */
    proc->last_frame.raw_pdu_bytes = (uint16_t)frame_bytes;
    proc->frame_ready = 1;

    ble_dec_emit(proc);
}

/* ---------------------------------------------------------------------------
 * Drain loop: advance the state machine over buffered bits
 * ---------------------------------------------------------------------------*/

static ble_status_t ble_drain(ble_bitstream_decoder_t *proc)
{
    for (;;)
    {
        if (proc->state == BLE_DEC_SEARCH)
        {
            if (proc->cand_bits < BLE_PREAMBLE_BITS)
                return BLE_SEARCHING;

            /* Only the newest 8-bit window can be a fresh preamble. */
            uint8_t w = ble_window8(proc->cand,
                                    proc->cand_bits - BLE_PREAMBLE_BITS);
            if (w == BLE_PREAMBLE_PATTERN_1 || w == BLE_PREAMBLE_PATTERN_2)
            {
                /* Keep only the preamble bits as the candidate start. */
                ble_shift_bits(proc, proc->cand_bits - BLE_PREAMBLE_BITS);
                proc->detected_preamble = w;
                proc->state = BLE_DEC_COLLECT_AA;
                continue;
            }

            /* Not a preamble: drop the oldest bit and wait for more. */
            ble_shift_bits(proc, 1u);
            return BLE_SEARCHING;
        }

        if (proc->state == BLE_DEC_COLLECT_AA)
        {
            if (proc->cand_bits < BLE_AA_END_BITS)
                return BLE_COLLECTING;
            if (!ble_classify(proc))
                continue;
            continue;
        }

        /* BLE_DEC_COLLECT_PDU */
        unsigned int pdu_bits = proc->cand_bits - BLE_AA_END_BITS;
        if (!proc->header_decoded)
        {
            if (pdu_bits < BLE_HEADER_BITS)
                return BLE_COLLECTING;

            uint8_t header[2];
            header[0] = proc->cand[5];
            header[1] = proc->cand[6];
            ble_dewhiten(header, sizeof(header), proc->channel_index);
            if (proc->is_data_candidate &&
                !ble_data_header_plausible(header))
            {
                /* Spec-impossible header: rescan, never drop bits. */
                ble_reject_and_rescan(proc);
                continue;
            }
            proc->pdu_target_bits =
                (2u + ble_payload_length_from_header(header) + BLE_CRC_BYTES) * 8u;
            proc->header_decoded = 1;
        }
        if (pdu_bits < proc->pdu_target_bits)
            return BLE_COLLECTING;

        if (!proc->is_data_candidate)
        {
            ble_complete_adv_frame(proc);
            ble_finish_candidate(proc);
            continue;
        }

        /* Data candidate: always emit it as a raw frame. The consumer owns
         * CRC gating and CRCInit recovery. Rescan from the next preamble so
         * a real packet embedded in noise (or a false candidate) is never
         * lost; loop to also emit any candidate already buffered by the
         * rescan (the old CRC-gate failure path did the same). */
        ble_complete_data_frame(proc);
        ble_reject_and_rescan(proc);
        if (proc->state == BLE_DEC_SEARCH)
            return BLE_SEARCHING;
        continue;
    }
}

/* ---------------------------------------------------------------------------
 * API
 * ---------------------------------------------------------------------------*/

void ble_bitstream_decoder_init(ble_bitstream_decoder_t *proc,
                                 uint8_t channel_index)
{
    if (!proc)
        return;

    memset(proc, 0, sizeof(*proc));
    proc->channel_index = channel_index;
    proc->state = BLE_DEC_SEARCH;
}

ble_status_t ble_bitstream_decoder_push_bit(ble_bitstream_decoder_t *proc, uint8_t bit)
{
    if (!proc)
        return BLE_ERROR;

    uint8_t b = bit ? 1u : 0u;

    /* Fast path for the (overwhelmingly common) idle search: fewer than 8
     * bits are buffered, all in cand[0]. Same result as the generic
     * append + ble_drain() below, without the per-bit buffer shuffling. */
    if (proc->state == BLE_DEC_SEARCH && proc->cand_bits < BLE_PREAMBLE_BITS)
    {
        ble_status_t r = BLE_SEARCHING;
        unsigned int n = proc->cand_bits;
        if (n < BLE_PREAMBLE_BITS - 1u)
        {
            proc->cand[0] |= (uint8_t)(b << n);
            proc->cand_bits = n + 1u;
        }
        else
        {
            uint8_t w = (uint8_t)(proc->cand[0] | (b << 7u));
            if (w == BLE_PREAMBLE_PATTERN_1 || w == BLE_PREAMBLE_PATTERN_2)
            {
                proc->cand[0] = w;
                proc->cand_bits = BLE_PREAMBLE_BITS;
                proc->detected_preamble = w;
                proc->state = BLE_DEC_COLLECT_AA;
                r = BLE_COLLECTING;
            }
            else
            {
                proc->cand[0] = (uint8_t)(w >> 1u);
                proc->cand_bits = BLE_PREAMBLE_BITS - 1u;
            }
        }
        return proc->pending_count > 0 ? BLE_VALID_PACKET : r;
    }

    if (proc->cand_bits >= BLE_CANDIDATE_MAX_BITS)
    {
        /* Defensive: the buffer cannot fill legitimately (candidates are
         * length-bounded below the capacity). Reject the candidate. */
        ble_restart_search(proc);
        return BLE_ERROR;
    }

    ble_set_bit(proc->cand, proc->cand_bits, b);
    proc->cand_bits++;

    ble_status_t r = ble_drain(proc);
    if (proc->pending_count > 0)
        return BLE_VALID_PACKET;
    return r;
}

int ble_bitstream_decoder_get_frame(ble_bitstream_decoder_t *proc, ble_frame_t *out)
{
    if (!proc || !out || proc->pending_count == 0u)
        return -1;

    memcpy(out, &proc->pending[0], sizeof(*out));
    memmove(&proc->pending[0], &proc->pending[1],
            (size_t)(proc->pending_count - 1u) * sizeof(ble_frame_t));
    proc->pending_count--;
    return 0;
}

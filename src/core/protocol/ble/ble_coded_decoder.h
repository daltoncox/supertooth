/**
 * @file ble_coded_decoder.h
 * @brief LE Coded PHY receiver on 1 Msym/s soft symbols (Core Vol 6 Part B
 *        2.2, 3.3).
 *
 * Air format, 1 Msym/s GFSK (the LE 1M modulation):
 *
 *   preamble   80 symbols: '00111100' x 10 (uncoded)
 *   FEC block 1   AA (32) + CI (2) + TERM1 (3) bits, always S=8
 *   FEC block 2   PDU + CRC + TERM2 (3) bits, S=8 (CI=0) or S=2 (CI=1)
 *
 * Each FEC block is rate-1/2, K=4 convolutionally encoded from the zero
 * state (G0 = 1+D+D^2+D^3, G1 = 1+D^2+D^3; a0 sent before a1) and closed by
 * its three TERM zero bits, then pattern mapped: S=8 sends each coded bit
 * as four symbols (0 -> 0011, 1 -> 1100), S=2 as one. PDU and CRC are
 * whitened before encoding, so the decoded block 2 is exactly the
 * still-whitened PDU + CRC an LE 1M frame carries: frames go to the same
 * registry / codec path, stamped RECEIVER_PHY_LE_CODED_S8 / _S2.
 *
 * Detection: the last 64 symbols against eight preamble cycles (a hard
 * error count as a cheap prefilter, then a normalised soft correlation).
 * The match fires anywhere from ~3 to 8 cycles into the 10-cycle preamble
 * (the window may still hold noise from before it), so the preamble's end
 * is not known: block 1 is decoded at each of the next
 * BLE_CODED_ALIGN_CYCLES + 1 cycle boundaries, each start scored as a whole
 * hypothesis (cycles before it as preamble plus block 1's Viterbi
 * agreement), and the best wins. Both blocks use a soft-decision Viterbi
 * (the Coded PHY's range gain comes from soft decoding).
 */
#ifndef BLE_CODED_DECODER_H
#define BLE_CODED_DECODER_H

#include <stdbool.h>
#include <stdint.h>

#include "ble_bitstream_decoder.h"

#ifdef __cplusplus
extern "C" {
#endif

/** Preamble gate: at most this many of the last 64 hard symbols differ
 *  from the pattern (cheap prefilter), and their soft correlation with it,
 *  normalised by their magnitude, is at least BLE_CODED_PRE_MIN_CORR. */
#define BLE_CODED_PRE_MAX_ERRORS 20u
#define BLE_CODED_PRE_MIN_CORR 0.6f
/** Block 1 is kept only when its decoded path agrees with the received
 *  coded-bit LLRs at least this much (normalised; noise scores ~0.3). */
#define BLE_CODED_BLOCK1_MIN_QUALITY 0.85f
/** Block 1 start candidates: cycle boundaries 0..this after the match. */
#define BLE_CODED_ALIGN_CYCLES 8u
/** FEC block 1 info bits (AA + CI + TERM1) and symbols (S=8). */
#define BLE_CODED_BLOCK1_BITS 37u
#define BLE_CODED_BLOCK1_SYMBOLS (BLE_CODED_BLOCK1_BITS * 8u)
/** Block 2 info bits decoded (truncated) to read the PDU header. */
#define BLE_CODED_HDR_PROBE_BITS 32u
/** Largest FEC block 2: PDU + CRC + TERM2. */
#define BLE_CODED_BLOCK2_MAX_BITS ((BLE_PDU_MAX_BYTES + BLE_CRC_BYTES) * 8u + 3u)
#define BLE_CODED_MAX_SYMBOLS \
    (BLE_CODED_ALIGN_CYCLES * 8u + BLE_CODED_BLOCK1_SYMBOLS + \
     BLE_CODED_BLOCK2_MAX_BITS * 8u)

typedef enum {
    BLE_CODED_SEARCH = 0,
    BLE_CODED_ALIGN,      /* matched: collecting block 1 at every candidate start */
    BLE_CODED_HEADER,     /* collecting enough of block 2 for the header */
    BLE_CODED_BLOCK2,     /* collecting the rest of block 2 */
} ble_coded_state_t;

/** Frames queued between push and get_frame. */
#define BLE_CODED_FRAME_QUEUE 2u

typedef struct {
    uint8_t channel_index;   /* whitening seed */
    ble_coded_state_t state;

    uint64_t hard;           /* last 64 hard symbols, newest in bit 0 */
    float ring[64];          /* last 64 soft symbols (SEARCH) */
    unsigned int ring_pos;   /* next ring slot */

    float *soft;             /* BLE_CODED_MAX_SYMBOLS: block 1 then block 2 */
    unsigned int nsoft;
    unsigned int need;       /* symbols needed before the next step */

    uint32_t access_address;
    unsigned int s;          /* block 2 coding: 8 or 2 */
    unsigned int block2_bits;

    uint8_t *survivors;      /* Viterbi decisions, one byte per step */
    float llr[2u * BLE_CODED_BLOCK2_MAX_BITS];
    uint8_t bits[BLE_CODED_BLOCK2_MAX_BITS];

    ble_frame_t pending[BLE_CODED_FRAME_QUEUE];
    uint8_t pending_count;
} ble_coded_decoder_t;

/** Allocate buffers; returns 0 / -1. Free with ble_coded_decoder_free(). */
int ble_coded_decoder_init(ble_coded_decoder_t *d, uint8_t channel_index);
void ble_coded_decoder_free(ble_coded_decoder_t *d);

/** Push one soft symbol (positive = 1). Returns BLE_SEARCHING while idle,
 *  BLE_COLLECTING inside a candidate, BLE_VALID_PACKET while frames are
 *  queued for ble_coded_decoder_get_frame(). */
ble_status_t ble_coded_decoder_push(ble_coded_decoder_t *d, float soft);

/** Pop the oldest queued frame. Returns 0, or -1 when none. */
int ble_coded_decoder_get_frame(ble_coded_decoder_t *d, ble_frame_t *out);

/** Soft-decision Viterbi for the LE Coded K=4 code over @p nbits info bits.
 *  @p llr holds 2 * @p nbits coded-bit LLRs (a0, a1 per bit; positive =
 *  1). @p terminated forces the zero end state (TERM bits included in
 *  nbits). @p survivors needs nbits bytes. Writes bits[0..nbits). Exposed
 *  for tests. */
void ble_coded_viterbi(const float *llr, unsigned int nbits, bool terminated,
                       uint8_t *survivors, uint8_t *bits);

#ifdef __cplusplus
}
#endif

#endif /* BLE_CODED_DECODER_H */

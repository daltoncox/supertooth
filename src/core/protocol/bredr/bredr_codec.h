/**
 * @file bredr_codec.h
 * @brief BR/EDR codec: packet-type facts, header/payload FEC and whitening,
 *        HEC/CRC checks, and semantic frame decode.
 */

#ifndef BREDR_CODEC_H
#define BREDR_CODEC_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "bredr_bitstream_decoder.h"
#include "phy.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ---------------------------------------------------------------------------
 * Constants
 * ---------------------------------------------------------------------------*/

#define BREDR_ACL_MAX_USER_PAYLOAD_BYTES 1021u
#define BREDR_SYNC_MAX_PAYLOAD_BYTES 540u

/** Logical (FEC-decoded) header bits: LT_ADDR(3) TYPE(4) FLOW ARQN SEQN HEC(8). */
#define BREDR_HEADER_BITS 18u
/** Whitening-sequence position of the first payload bit (after the header). */
#define BREDR_PAYLOAD_WHITENING_OFFSET BREDR_HEADER_BITS
/** CRC-16 trailer on payloads that carry one. */
#define BREDR_CRC_BYTES 2u

/** Header decodes needing at most this many 1/3-FEC corrections are accepted
 * for display and tracking; recovery accepts only error-free headers. */
#define BREDR_HEADER_FEC_TOLERANT 3
#define BREDR_HEADER_FEC_STRICT 0

/** True for the General/Limited Inquiry Access Code LAPs. */
static inline bool bredr_lap_is_inquiry(uint32_t lap)
{
    lap &= BREDR_LAP_MASK;
    return lap == BREDR_LAP_GIAC || lap == BREDR_LAP_LIAC;
}

/* ---------------------------------------------------------------------------
 * Packet types
 * ---------------------------------------------------------------------------*/

/** 4-bit Basic Rate packet TYPE codes (Core Vol 2 Part B 6.5). */
typedef enum
{
    BREDR_PT_NULL = 0x0,
    BREDR_PT_POLL = 0x1,
    BREDR_PT_FHS = 0x2,
    BREDR_PT_DM1 = 0x3,
    BREDR_PT_DH1 = 0x4,
    BREDR_PT_HV1 = 0x5,
    BREDR_PT_HV2 = 0x6,
    BREDR_PT_HV3 = 0x7, /* also EV3 on an eSCO link */
    BREDR_PT_DV = 0x8,
    BREDR_PT_AUX1 = 0x9,
    BREDR_PT_DM3 = 0xA,
    BREDR_PT_DH3 = 0xB,
    BREDR_PT_EV4 = 0xC,
    BREDR_PT_EV5 = 0xD,
    BREDR_PT_DM5 = 0xE,
    BREDR_PT_DH5 = 0xF,
} bredr_packet_type_t;

typedef enum
{
    BREDR_PAYLOAD_FAMILY_NONE = 0,
    BREDR_PAYLOAD_FAMILY_CONTROL,
    BREDR_PAYLOAD_FAMILY_FHS,
    BREDR_PAYLOAD_FAMILY_ACL,
    BREDR_PAYLOAD_FAMILY_SCO,
    BREDR_PAYLOAD_FAMILY_ESCO,
    BREDR_PAYLOAD_FAMILY_HYBRID,
    BREDR_PAYLOAD_FAMILY_UNKNOWN,
} bredr_payload_family_t;

typedef enum
{
    BREDR_FEC_MODE_NONE = 0,
    BREDR_FEC_MODE_1_3,
    BREDR_FEC_MODE_2_3,
} bredr_fec_mode_t;

/** Static facts about one packet TYPE code. */
typedef struct
{
    const char *name;
    bredr_payload_family_t family;
    bredr_fec_mode_t fec;
    /** Maximum on-air payload bits (FEC-encoded, as captured). */
    uint16_t max_air_bits;
    /** ACL payload-header bytes (1 single-slot, 2 multi-slot; 0 = none). */
    uint8_t acl_header_bytes;
    /** Maximum ACL user-payload bytes (0 = not an ACL-style payload). */
    uint16_t acl_max_user_bytes;
    /** ACL payload ends in a CRC-16 (AUX1 does not). */
    bool has_crc;
    /** SCO/eSCO payload bytes; 0 = not synchronous. */
    uint16_t sync_bytes;
    /** Largest payload+CRC length searched for an eSCO CRC match (an HV3
     * code may carry EV3 up to 30+2 bytes); 0 = plain SCO, no search. */
    uint16_t esco_max_bytes;
} bredr_type_info_t;

/** Facts for TYPE code @p type (only the low 4 bits are used). */
const bredr_type_info_t *bredr_type_info(uint8_t type);

static inline const char *bredr_packet_type_name(uint8_t type)
{
    return bredr_type_info(type)->name;
}

/**
 * @brief PHY a TYPE code is sent with on an EDR (LMP ptt=1) link.
 *
 * Core Vol 2 Part B 6.5: NULL, POLL, FHS, DM1, HV1 and AUX1 (0x0-0x3, 0x5,
 * 0x9) are always GFSK (RECEIVER_PHY_BR); every other code names an EDR
 * packet whose number gives the rate (0x4 2-DH1, 0x6 2-EV3, 0x7 3-EV3,
 * 0x8 3-DH1, 0xA 2-DH3, 0xB 3-DH3, 0xC 2-EV5, 0xD 3-EV5, 0xE 2-DH5,
 * 0xF 3-DH5). On a basic-rate (ptt=0) link the same codes are DH1, HV2...
 */
receiver_phy_t bredr_edr_type_phy(uint8_t type);

/**
 * @brief TYPE name under @p phy: the EDR name ("2-DH5") when @p phy is an
 *        EDR PHY and the code has one, else the basic-rate name ("DH5").
 */
const char *bredr_packet_type_name_phy(uint8_t type, receiver_phy_t phy);

/**
 * @brief Name of packet-type key @p key (bredr_link_t.type_counts): TYPE
 *        code @p key & 0xF, read as its EDR packet when bit 4 is set.
 *
 * On an eSCO LT_ADDR (@p esco_lt) the basic-rate 0x7 is EV3, not HV3.
 */
const char *bredr_packet_key_name(unsigned int key, bool esco_lt);

/**
 * @brief Reconcile the signal's PHY verdict with a decoded header TYPE.
 *
 * The signal tells GFSK from DPSK robustly, its rate less so; the
 * HEC-protected TYPE then fixes the EDR rate (an EDR verdict of any rate,
 * including RECEIVER_PHY_EDR, becomes EDR_2M or EDR_3M). A TYPE that is
 * always GFSK overrides an EDR verdict. BR and UNKNOWN verdicts are kept.
 */
receiver_phy_t bredr_phy_for_type(receiver_phy_t signal_phy, uint8_t type);

/**
 * @brief Whether header TYPE @p type is possible for a packet whose payload
 *        the signal read as @p phy / @p presence (edr_payload_presence_t).
 *
 * The signal is independent of the header, so this is evidence against a
 * UAP/CLK1-6 candidate that dewhitens the header to @p type:
 *  - payload ABSENT  => NULL or POLL; PRESENT => neither;
 *  - an EDR verdict  => an EDR-capable code (never NULL/POLL/FHS/DM1/HV1/
 *                       AUX1), of the verdict's rate when it names one.
 * BR and UNKNOWN verdicts constrain nothing (on a ptt=0 link every code is
 * a basic-rate packet). Single verdicts can be wrong (collisions): callers
 * must not act on one contradiction alone.
 */
bool bredr_type_fits_signal(uint8_t type, receiver_phy_t phy, uint8_t presence);

/** EDR of any (or unknown) rate. */
static inline bool bredr_phy_is_edr(receiver_phy_t phy)
{
    return phy == RECEIVER_PHY_EDR_2M || phy == RECEIVER_PHY_EDR_3M ||
           phy == RECEIVER_PHY_EDR;
}

/* ---------------------------------------------------------------------------
 * Decoded packet
 * ---------------------------------------------------------------------------*/

typedef enum
{
    BREDR_DECODE_RAW_ONLY = 0,
    BREDR_DECODE_FAMILY_ONLY,
    BREDR_DECODE_PARTIAL_PAYLOAD,
    BREDR_DECODE_FULL_PAYLOAD,
} bredr_decode_status_t;

typedef enum
{
    BREDR_DECODE_LIMIT_NONE = 0,
    BREDR_DECODE_LIMIT_NO_HEADER,
    BREDR_DECODE_LIMIT_MISSING_CONTEXT,
    BREDR_DECODE_LIMIT_HEC_FAILED,
    BREDR_DECODE_LIMIT_UNSUPPORTED_PACKET_TYPE,
    BREDR_DECODE_LIMIT_UNSUPPORTED_PAYLOAD_CODING,
    BREDR_DECODE_LIMIT_TRUNCATED_PAYLOAD,
    BREDR_DECODE_LIMIT_IMPOSSIBLE_ACL_LENGTH,
    BREDR_DECODE_LIMIT_INVALID_ACL_HEADER,
    BREDR_DECODE_LIMIT_ESCO_CRC_UNRESOLVED,
    /** EDR packet: the payload is DPSK, not demodulated. */
    BREDR_DECODE_LIMIT_EDR_PAYLOAD,
} bredr_decode_limit_t;

typedef struct
{
    uint8_t lt_addr;
    uint8_t type;
    uint8_t flow;
    uint8_t arqn;
    uint8_t seqn;
    uint8_t hec;
    uint8_t hec_ok;
} bredr_decoded_header_t;

typedef struct
{
    uint8_t llid;    /* 0 = reserved, 1 = continuation, 2 = L2CAP start, 3 = LMP */
    uint8_t flow;    /* ACL flow-control bit */
    uint16_t length; /* user payload bytes (excludes payload header and CRC) */
    uint8_t user_payload[BREDR_ACL_MAX_USER_PAYLOAD_BYTES];
    uint8_t has_crc;
    uint16_t crc;
    uint8_t crc_ok;
} bredr_acl_payload_t;

typedef struct
{
    uint16_t payload_bytes;
    uint8_t payload[BREDR_SYNC_MAX_PAYLOAD_BYTES];
    uint8_t has_crc;
    uint16_t crc;
    uint8_t crc_ok;
    uint8_t is_esco;
} bredr_sync_packet_t;

typedef struct
{
    /** Physical-layer modulation/coding, propagated from the captured frame. */
    receiver_phy_t phy;
    bredr_decode_status_t status;
    bredr_decode_limit_t limit;
    bredr_payload_family_t family;
    uint16_t air_payload_bytes;
    uint16_t decoded_payload_bytes;
    bredr_decoded_header_t header;
    union
    {
        bredr_acl_payload_t acl;
        bredr_sync_packet_t sync;
    } payload;
} bredr_packet_t;

/* ---------------------------------------------------------------------------
 * Header
 * ---------------------------------------------------------------------------*/

/**
 * @brief FEC-decode (1/3 majority vote) and dewhiten a frame's header.
 *
 * Fills every field of @p out except hec_ok; zeroes it on failure. The FEC
 * correction count does not depend on @p clk6 (whitening follows FEC).
 *
 * @param max_fec_errors Reject decodes needing more 1/3-FEC corrections
 *                       (BREDR_HEADER_FEC_TOLERANT / _STRICT).
 * @return The FEC correction count, or -1 when the frame has no header or
 *         needs more than @p max_fec_errors corrections.
 */
int bredr_header_decode(const bredr_frame_t *frame, uint8_t clk6,
                        int max_fec_errors, bredr_decoded_header_t *out);

/**
 * @brief Candidate UAP implied by a decoded header's HEC.
 *
 * The HEC only narrows the UAP to one of (up to) 36 values for a given
 * header; callers confirm it with the payload CRC before trusting it.
 */
uint8_t bredr_header_uap(const bredr_decoded_header_t *hdr);

/**
 * @brief Whether @p frame's header passes its HEC for @p uap under @p clk6.
 *
 * @return false when the header is missing, needs more than
 *         @p max_fec_errors FEC corrections, or the HEC does not match.
 */
/**
 * @brief The CLK1-6 value whose whitening aliases @p clk6's, or -1.
 *
 * The HEC generator (x+1)(x^7+x^4+1) contains the whitening polynomial, so
 * for CLK1-6 pairs 63/0 and 31/32 every header that passes the HEC under one
 * also passes under the other (decoding to a different header, in a slot of
 * the opposite parity). A packet in such a slot cannot be placed from its
 * header alone.
 */
int bredr_clk6_alias(uint8_t clk6);

bool bredr_header_hec_ok(const bredr_frame_t *frame, uint8_t uap, uint8_t clk6,
                         int max_fec_errors);

/**
 * @brief Recover the candidate UAP from 10 header bits and the 8-bit HEC.
 *
 * The inverse of HEC generation: the HEC is run backwards through the LFSR
 * (XOR 0x65 on the MSB, consuming header bits MSB-first) and the result is
 * bit-reversed.
 *
 * @param data  Header bits: bit 0 = LT_ADDR[0] (first transmitted),
 *              bit 9 = SEQN.
 * @param hec   HEC register; bit 7 is the first bit transmitted.
 */
uint8_t bredr_decode_uap_from_hec(uint16_t data, uint8_t hec);

/* ---------------------------------------------------------------------------
 * FEC, whitening, CRC, sync word
 * ---------------------------------------------------------------------------*/

/**
 * @brief Decode 1/3-rate (repetition) FEC bits packed LSB-first.
 *
 * @param input_bit_count  Must be a multiple of 3.
 * @return Number of corrected bit disagreements, or -1 on invalid input.
 */
int bredr_fec_decode_1_3(const uint8_t *input_bits,
                         unsigned int input_bit_count,
                         uint8_t *output_bits,
                         unsigned int *output_bit_count);

/**
 * @brief Decode 2/3-rate FEC ((15,10) shortened Hamming) bits packed
 *        LSB-first.
 *
 * @param input_bit_count  Must be a multiple of 15.
 * @return Number of corrected codewords, or -1 on invalid input or an
 *         uncorrectable codeword.
 */
int bredr_fec_decode_2_3(const uint8_t *input_bits,
                         unsigned int input_bit_count,
                         uint8_t *output_bits,
                         unsigned int *output_bit_count);

/**
 * @brief Count the FEC blocks of @p mode (3-bit repetition groups or 15-bit
 *        codewords) that are valid as received, i.e. need no correction.
 *
 * @return The count, or -1 for BREDR_FEC_MODE_NONE or invalid input
 *         (@p bit_count must be a non-zero multiple of the block size).
 */
int bredr_fec_count_valid_blocks(bredr_fec_mode_t mode, const uint8_t *bits,
                                 unsigned int bit_count);

/**
 * @brief Apply (or undo: it is a symmetric XOR) BR/EDR whitening.
 *
 * @param src           Packed bits (LSB-first).
 * @param src_bits      Number of valid bits in @p src.
 * @param clk6          CLK1-6 whitening key (0-63).
 * @param offset_bits   Whitening-sequence position of @p src's first bit
 *                      (0 for the header, BREDR_PAYLOAD_WHITENING_OFFSET for
 *                      the payload).
 * @param dst           Output buffer.
 * @param dst_capacity  Capacity of @p dst in bytes.
 * @return              Bytes written to @p dst.
 */
unsigned int bredr_whiten(const uint8_t *src, unsigned int src_bits,
                          uint8_t clk6, unsigned int offset_bits,
                          uint8_t *dst, unsigned int dst_capacity);

/**
 * @brief BR/EDR payload CRC-16 (Core Vol 2 Part B 7.1.1).
 *
 * The register is seeded with the bit-reversed UAP in the high byte; bits
 * are consumed in air order. The low byte of the result is the first CRC
 * byte on air.
 */
uint16_t bredr_payload_crc(const uint8_t *data, unsigned int bit_count,
                           uint8_t uap);

/** True when the CRC-16 stored right after the first @p data_bytes bytes of
 * @p payload matches the CRC of those bytes. */
bool bredr_payload_crc_matches(const uint8_t *payload, unsigned int data_bytes,
                               uint8_t uap);

/**
 * @brief 64-bit sync word for a 24-bit LAP ((64,30) block code, Core Vol 2
 *        Part B 6.3.3). Bit 0 is transmitted first.
 */
uint64_t bredr_gen_syncword(uint32_t lap);

/* ---------------------------------------------------------------------------
 * Names / formatting
 * ---------------------------------------------------------------------------*/

const char *bredr_payload_family_name(bredr_payload_family_t family);
const char *bredr_decode_limit_desc(bredr_decode_limit_t limit);
const char *bredr_llid_name(uint8_t llid);

/** "0xUULLLLLL", or "0x??LLLLLL" while the UAP is unknown. Inquiry LAPs
 * always show the DCI, their well-known UAP. */
void bredr_format_bdaddr(char *buf, size_t len, uint32_t lap, uint8_t uap,
                         bool uap_valid);

/* ---------------------------------------------------------------------------
 * Frame decode
 * ---------------------------------------------------------------------------*/

/**
 * @brief Decode a captured frame given its piconet's UAP and CLK1-6.
 *
 * @p out is always filled; status/limit describe how far decoding got.
 *
 * @return 0 when the header decoded and passed its HEC (payload progress is
 *         in out->status), -1 otherwise (no header, HEC failure, or
 *         invalid arguments).
 */
int bredr_decode_frame(const bredr_frame_t *frame, uint8_t uap, uint8_t clk6,
                       bredr_packet_t *out);

#ifdef __cplusplus
}
#endif

#endif /* BREDR_CODEC_H */

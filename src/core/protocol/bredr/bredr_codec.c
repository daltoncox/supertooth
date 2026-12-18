/**
 * @file bredr_codec.c
 * @brief BR/EDR codec (see bredr_codec.h).
 */

#include "bredr_codec.h"

#include <inttypes.h>
#include <stdio.h>
#include <string.h>

#include "bt_bits.h"

/* ---------------------------------------------------------------------------
 * Packet-type table (Core Vol 2 Part B 6.5)
 * ---------------------------------------------------------------------------*/

#define ACL(name, fec, air, hdr, max_user, crc)                               \
    {name, BREDR_PAYLOAD_FAMILY_ACL, fec, air, hdr, max_user, crc, 0, 0}
#define SYNC(name, family, fec, air, bytes, esco_max)                         \
    {name, family, fec, air, 0, 0, false, bytes, esco_max}

static const bredr_type_info_t s_type_info[16] = {
    [BREDR_PT_NULL] = {"NULL", BREDR_PAYLOAD_FAMILY_CONTROL, BREDR_FEC_MODE_NONE, 0, 0, 0, false, 0, 0},
    [BREDR_PT_POLL] = {"POLL", BREDR_PAYLOAD_FAMILY_CONTROL, BREDR_FEC_MODE_NONE, 0, 0, 0, false, 0, 0},
    [BREDR_PT_FHS] = {"FHS", BREDR_PAYLOAD_FAMILY_FHS, BREDR_FEC_MODE_2_3, 240, 0, 0, true, 0, 0},
    [BREDR_PT_DM1] = ACL("DM1", BREDR_FEC_MODE_2_3, 240, 1, 17, true),
    [BREDR_PT_DH1] = ACL("DH1", BREDR_FEC_MODE_NONE, 240, 1, 27, true),
    [BREDR_PT_HV1] = SYNC("HV1", BREDR_PAYLOAD_FAMILY_SCO, BREDR_FEC_MODE_1_3, 240, 10, 0),
    [BREDR_PT_HV2] = SYNC("HV2", BREDR_PAYLOAD_FAMILY_SCO, BREDR_FEC_MODE_2_3, 240, 20, 0),
    [BREDR_PT_HV3] = SYNC("HV3", BREDR_PAYLOAD_FAMILY_SCO, BREDR_FEC_MODE_NONE, 256, 30, 32),
    /* DV: 80 voice bits + a 2/3-FEC data field (1-byte header, up to 9
     * bytes, CRC: 96 bits in 10 codewords = 150 bits). */
    [BREDR_PT_DV] = {"DV", BREDR_PAYLOAD_FAMILY_HYBRID, BREDR_FEC_MODE_NONE, 230, 1, 9, true, 0, 0},
    [BREDR_PT_AUX1] = ACL("AUX1", BREDR_FEC_MODE_NONE, 240, 1, 29, false),
    [BREDR_PT_DM3] = ACL("DM3", BREDR_FEC_MODE_2_3, 1500, 2, 121, true),
    [BREDR_PT_DH3] = ACL("DH3", BREDR_FEC_MODE_NONE, 1496, 2, 183, true),
    [BREDR_PT_EV4] = SYNC("EV4", BREDR_PAYLOAD_FAMILY_ESCO, BREDR_FEC_MODE_2_3, 1470, 122, 122),
    [BREDR_PT_EV5] = SYNC("EV5", BREDR_PAYLOAD_FAMILY_ESCO, BREDR_FEC_MODE_NONE, 1456, 182, 182),
    [BREDR_PT_DM5] = ACL("DM5", BREDR_FEC_MODE_2_3, 2745, 2, 224, true),
    [BREDR_PT_DH5] = ACL("DH5", BREDR_FEC_MODE_NONE, 2744, 2, 339, true),
};

#undef ACL
#undef SYNC

const bredr_type_info_t *bredr_type_info(uint8_t type)
{
    return &s_type_info[type & 0x0Fu];
}

/* EDR (ptt=1) names and rates per TYPE code; NULL name = always GFSK. */
static const struct
{
    const char *name;
    receiver_phy_t phy;
    bredr_payload_family_t family;
} s_edr_type[16] = {
    [0x4] = {"2-DH1", RECEIVER_PHY_EDR_2M, BREDR_PAYLOAD_FAMILY_ACL},
    [0x6] = {"2-EV3", RECEIVER_PHY_EDR_2M, BREDR_PAYLOAD_FAMILY_ESCO},
    [0x7] = {"3-EV3", RECEIVER_PHY_EDR_3M, BREDR_PAYLOAD_FAMILY_ESCO},
    [0x8] = {"3-DH1", RECEIVER_PHY_EDR_3M, BREDR_PAYLOAD_FAMILY_ACL},
    [0xA] = {"2-DH3", RECEIVER_PHY_EDR_2M, BREDR_PAYLOAD_FAMILY_ACL},
    [0xB] = {"3-DH3", RECEIVER_PHY_EDR_3M, BREDR_PAYLOAD_FAMILY_ACL},
    [0xC] = {"2-EV5", RECEIVER_PHY_EDR_2M, BREDR_PAYLOAD_FAMILY_ESCO},
    [0xD] = {"3-EV5", RECEIVER_PHY_EDR_3M, BREDR_PAYLOAD_FAMILY_ESCO},
    [0xE] = {"2-DH5", RECEIVER_PHY_EDR_2M, BREDR_PAYLOAD_FAMILY_ACL},
    [0xF] = {"3-DH5", RECEIVER_PHY_EDR_3M, BREDR_PAYLOAD_FAMILY_ACL},
};

receiver_phy_t bredr_edr_type_phy(uint8_t type)
{
    const unsigned int t = type & 0x0Fu;
    return s_edr_type[t].name ? s_edr_type[t].phy : RECEIVER_PHY_BR;
}

const char *bredr_packet_type_name_phy(uint8_t type, receiver_phy_t phy)
{
    const unsigned int t = type & 0x0Fu;
    if (bredr_phy_is_edr(phy) && s_edr_type[t].name)
        return s_edr_type[t].name;
    return bredr_packet_type_name(type);
}

const char *bredr_packet_key_name(unsigned int key, bool esco_lt)
{
    const unsigned int t = key & 0x0Fu;
    if ((key & 0x10u) && s_edr_type[t].name)
        return s_edr_type[t].name;
    if (esco_lt && t == BREDR_PT_HV3)
        return "EV3";
    return bredr_packet_type_name((uint8_t)t);
}

bool bredr_type_fits_signal(uint8_t type, receiver_phy_t phy, uint8_t presence)
{
    const uint8_t t = type & 0x0Fu;
    const bool control = t == BREDR_PT_NULL || t == BREDR_PT_POLL;
    if (presence == EDR_PAYLOAD_ABSENT && !control)
        return false;
    if (presence == EDR_PAYLOAD_PRESENT && control)
        return false;
    if (phy == RECEIVER_PHY_EDR_2M || phy == RECEIVER_PHY_EDR_3M)
        return s_edr_type[t].name && s_edr_type[t].phy == phy;
    if (phy == RECEIVER_PHY_EDR)
        return s_edr_type[t].name != NULL;
    return true;
}

receiver_phy_t bredr_phy_for_type(receiver_phy_t signal_phy, uint8_t type)
{
    if (!bredr_phy_is_edr(signal_phy))
        return signal_phy;
    return bredr_edr_type_phy(type);
}

/* ---------------------------------------------------------------------------
 * Whitening (Core Vol 2 Part B 7.2): a 127-bit sequence whose start position
 * is selected by CLK1-6.
 * ---------------------------------------------------------------------------*/

#define WHITENING_PERIOD 127u

static const uint8_t s_whitening_indices[64] = {
    99, 85, 17, 50, 102, 58, 108, 45, 92, 62, 32, 118, 88, 11, 80, 2,
    37, 69, 55,  8,  20, 40,  74,114, 15,106, 30, 78, 53, 72, 28,26,
    68,  7, 39,113, 105, 77,  71, 25, 84, 49,  57, 44, 61,117, 10, 1,
   123,124, 22,125, 111, 23,  42,126,  6,112,  76, 24, 48, 43,116, 0
};

static const uint8_t s_whitening_data[WHITENING_PERIOD] = {
    1,1,1,0,0,0,1,1,1,0,1,1,0,0,0,1,0,1,0,0,1,0,1,1,1,1,1,0,
    1,0,1,0,1,0,0,0,0,1,0,1,1,0,1,1,1,1,0,0,1,1,1,0,0,1,0,1,
    0,1,1,0,0,1,1,0,0,0,0,0,1,1,0,1,1,0,1,0,1,1,1,0,1,0,0,0,
    1,1,0,0,1,0,0,0,1,0,0,0,0,0,0,1,0,0,1,0,0,1,1,0,1,0,0,1,
    1,1,1,0,1,1,1,0,0,0,0,1,1,1,1
};

static unsigned int whitening_start(uint8_t clk6, unsigned int offset_bits)
{
    return (s_whitening_indices[clk6 & 0x3Fu] + offset_bits) % WHITENING_PERIOD;
}

unsigned int bredr_whiten(const uint8_t *src, unsigned int src_bits,
                          uint8_t clk6, unsigned int offset_bits,
                          uint8_t *dst, unsigned int dst_capacity)
{
    if (!src || !dst || dst_capacity == 0u)
        return 0u;

    unsigned int bytes = (src_bits + 7u) / 8u;
    if (bytes > dst_capacity)
        bytes = dst_capacity;
    if (src_bits > bytes * 8u)
        src_bits = bytes * 8u;

    memset(dst, 0, bytes);
    unsigned int index = whitening_start(clk6, offset_bits);
    for (unsigned int i = 0u; i < src_bits; i++)
    {
        bt_bit_or(dst, i, bt_bit_get(src, i) ^ s_whitening_data[index]);
        index = (index + 1u) % WHITENING_PERIOD;
    }
    return bytes;
}

/* ---------------------------------------------------------------------------
 * FEC
 * ---------------------------------------------------------------------------*/

/* Syndrome of a (15,10) codeword. The spec generator is
 * g(D) = (D+1)(D^4+D+1) = D^5+D^4+D^2+1 (0x35) with the first on-air bit as
 * the highest-order coefficient; with the first air bit stored at value
 * bit 0 the effective generator is its reciprocal, x^5+x^3+x+1 (0x2B). */
static uint8_t fec_2_3_syndrome(uint16_t codeword)
{
    uint16_t rem = codeword;
    for (int bit = 14; bit >= 5; bit--)
        if (rem & (1u << bit))
            rem ^= (uint16_t)(0x2Bu << (bit - 5));
    return (uint8_t)(rem & 0x1Fu);
}

/* Ones in the 3-bit repetition group starting at @p pos. */
static unsigned int fec_1_3_ones(const uint8_t *bits, unsigned int pos)
{
    return bt_bit_get(bits, pos) + bt_bit_get(bits, pos + 1u) +
           bt_bit_get(bits, pos + 2u);
}

int bredr_fec_decode_1_3(const uint8_t *input_bits,
                         unsigned int input_bit_count,
                         uint8_t *output_bits,
                         unsigned int *output_bit_count)
{
    if (!input_bits || !output_bits || !output_bit_count ||
        (input_bit_count % 3u) != 0u)
        return -1;

    unsigned int n = input_bit_count / 3u;
    int errors = 0;
    memset(output_bits, 0, (n + 7u) / 8u);
    for (unsigned int i = 0u; i < n; i++)
    {
        unsigned int ones = fec_1_3_ones(input_bits, i * 3u);
        uint8_t bit = (uint8_t)(ones >= 2u);
        errors += (int)(bit ? 3u - ones : ones);
        bt_bit_or(output_bits, i, bit);
    }
    *output_bit_count = n;
    return errors;
}

/* Decode up to @p blocks (15,10) codewords in order, stopping at the first
 * uncorrectable one. Sets *good_blocks to the count decoded and returns the
 * number of single-bit corrections. */
static int fec_2_3_decode_prefix(const uint8_t *input_bits, unsigned int blocks,
                                 uint8_t *output_bits, unsigned int *good_blocks)
{
    int corrected = 0;
    unsigned int b = 0u;
    memset(output_bits, 0, (blocks * 10u + 7u) / 8u);
    for (; b < blocks; b++)
    {
        uint16_t cw = (uint16_t)bt_bits_read(input_bits, b * 15u, 15u);
        if (fec_2_3_syndrome(cw) != 0u)
        {
            /* Single-bit correction: try every bit flip. */
            unsigned int bit = 0u;
            while (bit < 15u && fec_2_3_syndrome((uint16_t)(cw ^ (1u << bit))) != 0u)
                bit++;
            if (bit == 15u)
                break;
            cw ^= (uint16_t)(1u << bit);
            corrected++;
        }
        for (unsigned int i = 0u; i < 10u; i++)
            bt_bit_or(output_bits, b * 10u + i, (uint8_t)((cw >> i) & 1u));
    }
    *good_blocks = b;
    return corrected;
}

int bredr_fec_decode_2_3(const uint8_t *input_bits,
                         unsigned int input_bit_count,
                         uint8_t *output_bits,
                         unsigned int *output_bit_count)
{
    if (!input_bits || !output_bits || !output_bit_count ||
        (input_bit_count % 15u) != 0u)
        return -1;

    unsigned int blocks = input_bit_count / 15u;
    unsigned int good = 0u;
    int corrected = fec_2_3_decode_prefix(input_bits, blocks, output_bits, &good);
    if (good < blocks)
        return -1;
    *output_bit_count = blocks * 10u;
    return corrected;
}

int bredr_fec_count_valid_blocks(bredr_fec_mode_t mode, const uint8_t *bits,
                                 unsigned int bit_count)
{
    unsigned int block = (mode == BREDR_FEC_MODE_1_3)   ? 3u
                         : (mode == BREDR_FEC_MODE_2_3) ? 15u
                                                        : 0u;
    if (!bits || block == 0u || bit_count == 0u || (bit_count % block) != 0u)
        return -1;

    int valid = 0;
    for (unsigned int pos = 0u; pos < bit_count; pos += block)
    {
        if (mode == BREDR_FEC_MODE_1_3)
        {
            unsigned int ones = fec_1_3_ones(bits, pos);
            valid += (ones == 0u || ones == 3u);
        }
        else
        {
            valid += fec_2_3_syndrome((uint16_t)bt_bits_read(bits, pos, 15u)) == 0u;
        }
    }
    return valid;
}

/* ---------------------------------------------------------------------------
 * Header
 * ---------------------------------------------------------------------------*/

uint8_t bredr_decode_uap_from_hec(uint16_t data, uint8_t hec)
{
    for (int i = 9; i >= 0; i--)
    {
        if (hec & 0x80u)
            hec ^= 0x65u;
        hec = (uint8_t)((hec << 1) | (((hec >> 7) ^ (data >> i)) & 0x01u));
    }
    return bt_reverse8(hec);
}

int bredr_header_decode(const bredr_frame_t *frame, uint8_t clk6,
                        int max_fec_errors, bredr_decoded_header_t *out)
{
    memset(out, 0, sizeof(*out));
    if (!frame || !frame->has_header)
        return -1;

    /* 1/3 FEC: header bit k is the majority of raw bits 3k..3k+2. */
    uint32_t bits = 0u;
    int errors = 0;
    for (unsigned int k = 0u; k < BREDR_HEADER_BITS; k++)
    {
        unsigned int ones = bt_popcount64((frame->header_raw >> (3u * k)) & 7u);
        unsigned int bit = ones >= 2u;
        errors += (int)(bit ? 3u - ones : ones);
        bits |= (uint32_t)bit << k;
    }
    if (errors > max_fec_errors)
        return -1;

    unsigned int index = whitening_start(clk6, 0u);
    for (unsigned int k = 0u; k < BREDR_HEADER_BITS; k++)
    {
        bits ^= (uint32_t)s_whitening_data[index] << k;
        index = (index + 1u) % WHITENING_PERIOD;
    }

    out->lt_addr = (uint8_t)(bits & 0x7u);
    out->type = (uint8_t)((bits >> 3) & 0xFu);
    out->flow = (uint8_t)((bits >> 7) & 1u);
    out->arqn = (uint8_t)((bits >> 8) & 1u);
    out->seqn = (uint8_t)((bits >> 9) & 1u);
    out->hec = (uint8_t)(bits >> 10);
    return errors;
}

uint8_t bredr_header_uap(const bredr_decoded_header_t *hdr)
{
    uint16_t data = (uint16_t)(hdr->lt_addr | (hdr->type << 3) |
                               (hdr->flow << 7) | (hdr->arqn << 8) |
                               (hdr->seqn << 9));
    return bredr_decode_uap_from_hec(data, hdr->hec);
}

int bredr_clk6_alias(uint8_t clk6)
{
    switch (clk6 & 0x3Fu)
    {
    case 0u:  return 63;
    case 63u: return 0;
    case 31u: return 32;
    case 32u: return 31;
    default:  return -1;
    }
}

bool bredr_header_hec_ok(const bredr_frame_t *frame, uint8_t uap, uint8_t clk6,
                         int max_fec_errors)
{
    bredr_decoded_header_t hdr;
    return bredr_header_decode(frame, clk6, max_fec_errors, &hdr) >= 0 &&
           bredr_header_uap(&hdr) == uap;
}

/* ---------------------------------------------------------------------------
 * CRC, sync word
 * ---------------------------------------------------------------------------*/

uint16_t bredr_payload_crc(const uint8_t *data, unsigned int bit_count,
                           uint8_t uap)
{
    uint16_t reg = (uint16_t)(bt_reverse8(uap) << 8);
    for (unsigned int i = 0u; i < bit_count; i++)
    {
        uint8_t bit = bt_bit_get(data, i);
        reg = (uint16_t)((reg >> 1) | (((reg & 1u) ^ bit) << 15));
        reg = (uint16_t)(reg ^ ((reg & 0x8000u) >> 5));
        reg = (uint16_t)(reg ^ ((reg & 0x8000u) >> 12));
    }
    return reg;
}

bool bredr_payload_crc_matches(const uint8_t *payload, unsigned int data_bytes,
                               uint8_t uap)
{
    return bredr_payload_crc(payload, data_bytes * 8u, uap) ==
           bt_le16(&payload[data_bytes]);
}

/* (64,30) block code, polynomial 0260534236651, modified for the barker
 * code. Row i is XOR'd into the codeword when bit (23-i) of the LAP is set. */
static const uint64_t s_syncword_matrix[24] = {
    0xfe000002a0d1c014ULL, 0x01000003f0b9201fULL,
    0x008000033ae40edbULL, 0x004000035fca99b9ULL,
    0x002000036d5dd208ULL, 0x00100001b6aee904ULL,
    0x00080000db577482ULL, 0x000400006dabba41ULL,
    0x00020002f46d43f4ULL, 0x000100017a36a1faULL,
    0x00008000bd1b50fdULL, 0x000040029c3536aaULL,
    0x000020014e1a9b55ULL, 0x0000100265b5d37eULL,
    0x0000080132dae9bfULL, 0x000004025bd5ea0bULL,
    0x00000203ef526bd1ULL, 0x000001033511ab3cULL,
    0x000000819a88d59eULL, 0x00000040cd446acfULL,
    0x00000022a41aabb3ULL, 0x0000001390b5cb0dULL,
    0x0000000b0ae27b52ULL, 0x0000000585713da9ULL};

/* Codeword for LAP 0, already including the PN sequence and barker code. */
#define SYNCWORD_LAP0 0xb0000002c7820e7eULL

uint64_t bredr_gen_syncword(uint32_t lap)
{
    uint64_t codeword = SYNCWORD_LAP0;
    for (int i = 0; i < 24; i++)
        if (lap & (0x800000u >> i))
            codeword ^= s_syncword_matrix[i];
    return codeword;
}

/* ---------------------------------------------------------------------------
 * Names / formatting
 * ---------------------------------------------------------------------------*/

const char *bredr_payload_family_name(bredr_payload_family_t family)
{
    switch (family)
    {
    case BREDR_PAYLOAD_FAMILY_NONE:    return "None";
    case BREDR_PAYLOAD_FAMILY_CONTROL: return "Control";
    case BREDR_PAYLOAD_FAMILY_FHS:     return "FHS";
    case BREDR_PAYLOAD_FAMILY_ACL:     return "ACL";
    case BREDR_PAYLOAD_FAMILY_SCO:     return "SCO";
    case BREDR_PAYLOAD_FAMILY_ESCO:    return "eSCO";
    case BREDR_PAYLOAD_FAMILY_HYBRID:  return "Hybrid";
    default:                           return "Unknown";
    }
}

const char *bredr_decode_limit_desc(bredr_decode_limit_t limit)
{
    switch (limit)
    {
    case BREDR_DECODE_LIMIT_NONE:                      return "none";
    case BREDR_DECODE_LIMIT_NO_HEADER:                 return "no header available";
    case BREDR_DECODE_LIMIT_MISSING_CONTEXT:           return "missing UAP/CLK1-6 context";
    case BREDR_DECODE_LIMIT_HEC_FAILED:                return "header HEC failed";
    case BREDR_DECODE_LIMIT_UNSUPPORTED_PACKET_TYPE:   return "packet type not yet supported";
    case BREDR_DECODE_LIMIT_UNSUPPORTED_PAYLOAD_CODING:return "payload coding not yet supported";
    case BREDR_DECODE_LIMIT_TRUNCATED_PAYLOAD:         return "payload shorter than indicated";
    case BREDR_DECODE_LIMIT_IMPOSSIBLE_ACL_LENGTH:     return "ACL length impossible for packet type";
    case BREDR_DECODE_LIMIT_INVALID_ACL_HEADER:        return "invalid ACL payload header";
    case BREDR_DECODE_LIMIT_ESCO_CRC_UNRESOLVED:       return "no valid eSCO CRC-backed payload length found";
    case BREDR_DECODE_LIMIT_EDR_PAYLOAD:               return "EDR payload (DPSK) is not demodulated";
    default:                                           return "unknown decode limit";
    }
}

const char *bredr_llid_name(uint8_t llid)
{
    switch (llid)
    {
    case 0u: return "Reserved for Future Use";
    case 1u: return "Continuation";
    case 2u: return "L2CAP Start";
    case 3u: return "Control/LMP";
    default: return "Unknown";
    }
}

void bredr_format_bdaddr(char *buf, size_t len, uint32_t lap, uint8_t uap,
                         bool uap_valid)
{
    lap &= BREDR_LAP_MASK;
    if (bredr_lap_is_inquiry(lap))
    {
        uap = BREDR_DCI;
        uap_valid = true;
    }
    if (uap_valid)
        snprintf(buf, len, "0x%02X%06" PRIX32, uap, lap);
    else
        snprintf(buf, len, "0x??%06" PRIX32, lap);
}

/* ---------------------------------------------------------------------------
 * Payload decode
 * ---------------------------------------------------------------------------*/

/* FEC-decode and dewhiten a frame's payload as type @p info. Captured bits
 * beyond the type's maximum are ignored; FEC input is trimmed to whole
 * blocks. Returns the decoded byte count (0 on FEC failure). */
static unsigned int decode_air_payload(const bredr_frame_t *frame,
                                       const bredr_type_info_t *info,
                                       uint8_t clk6, uint8_t *dst,
                                       unsigned int dst_capacity)
{
    unsigned int n = frame->air_payload_bits;
    if (n > info->max_air_bits)
        n = info->max_air_bits;

    if (info->fec == BREDR_FEC_MODE_NONE)
        return bredr_whiten(frame->air_payload, n, clk6,
                            BREDR_PAYLOAD_WHITENING_OFFSET, dst, dst_capacity);

    uint8_t decoded[BREDR_MAX_AIR_PAYLOAD_BYTES];
    unsigned int decoded_bits = 0u;
    if (info->fec == BREDR_FEC_MODE_1_3)
    {
        n -= n % 3u;
        if (!n || bredr_fec_decode_1_3(frame->air_payload, n, decoded, &decoded_bits) < 0)
            return 0u;
    }
    else
    {
        /* The capture runs to the type's maximum, past the end of a shorter
         * packet: keep the codewords up to the first uncorrectable one and
         * let the payload length decide whether the packet fits in them. */
        unsigned int good = 0u;
        (void)fec_2_3_decode_prefix(frame->air_payload, n / 15u, decoded, &good);
        decoded_bits = good * 10u;
        if (!decoded_bits)
            return 0u;
    }
    return bredr_whiten(decoded, decoded_bits, clk6,
                        BREDR_PAYLOAD_WHITENING_OFFSET, dst, dst_capacity);
}

static bool parse_acl_payload(const uint8_t *payload, unsigned int len,
                              const bredr_type_info_t *info, uint8_t uap,
                              bredr_acl_payload_t *out,
                              bredr_decode_limit_t *limit)
{
    unsigned int hdr_bytes = info->acl_header_bytes;
    if (len < hdr_bytes)
    {
        *limit = BREDR_DECODE_LIMIT_TRUNCATED_PAYLOAD;
        return false;
    }

    out->llid = (uint8_t)(payload[0] & 0x03u);
    out->flow = (uint8_t)((payload[0] >> 2) & 0x01u);
    out->length = (uint16_t)((payload[0] >> 3) & 0x1Fu);
    if (hdr_bytes == 2u)
        out->length |= (uint16_t)((payload[1] & 0x1Fu) << 5);

    if (out->length > info->acl_max_user_bytes)
    {
        *limit = BREDR_DECODE_LIMIT_IMPOSSIBLE_ACL_LENGTH;
        return false;
    }
    unsigned int data_bytes = hdr_bytes + out->length;
    if (len < data_bytes)
    {
        *limit = BREDR_DECODE_LIMIT_TRUNCATED_PAYLOAD;
        return false;
    }
    memcpy(out->user_payload, payload + hdr_bytes, out->length);

    if (info->has_crc && len >= data_bytes + BREDR_CRC_BYTES)
    {
        out->has_crc = 1u;
        out->crc = bt_le16(&payload[data_bytes]);
        out->crc_ok = bredr_payload_crc_matches(payload, data_bytes, uap);
    }
    *limit = BREDR_DECODE_LIMIT_NONE;
    return true;
}

/* SCO payloads have a fixed size. eSCO payloads carry a CRC but their length
 * is negotiated, so it is found by searching for a CRC match; an HV3 code
 * may be EV3 on an eSCO link and falls back to plain HV3 without a match. */
static bool parse_sync_payload(const uint8_t *payload, unsigned int len,
                               uint8_t type, const bredr_type_info_t *info,
                               uint8_t uap, bredr_sync_packet_t *out,
                               bredr_payload_family_t *family,
                               bredr_decode_limit_t *limit)
{
    if (info->esco_max_bytes != 0u)
    {
        if (len < 1u + BREDR_CRC_BYTES)
        {
            *limit = BREDR_DECODE_LIMIT_TRUNCATED_PAYLOAD;
            return false;
        }
        unsigned int search = len < info->esco_max_bytes ? len : info->esco_max_bytes;
        for (unsigned int total = 1u + BREDR_CRC_BYTES; total <= search; total++)
        {
            unsigned int data_bytes = total - BREDR_CRC_BYTES;
            if (!bredr_payload_crc_matches(payload, data_bytes, uap))
                continue;
            out->payload_bytes = (uint16_t)data_bytes;
            memcpy(out->payload, payload, data_bytes);
            out->has_crc = 1u;
            out->crc = bt_le16(&payload[data_bytes]);
            out->crc_ok = 1u;
            out->is_esco = 1u;
            *family = BREDR_PAYLOAD_FAMILY_ESCO;
            *limit = BREDR_DECODE_LIMIT_NONE;
            return true;
        }
        if (type != BREDR_PT_HV3)
        {
            *limit = BREDR_DECODE_LIMIT_ESCO_CRC_UNRESOLVED;
            return false;
        }
    }
    else if (len < info->sync_bytes)
    {
        *limit = BREDR_DECODE_LIMIT_TRUNCATED_PAYLOAD;
        return false;
    }

    unsigned int n = len < info->sync_bytes ? len : info->sync_bytes;
    out->payload_bytes = (uint16_t)n;
    memcpy(out->payload, payload, n);
    *limit = BREDR_DECODE_LIMIT_NONE;
    return true;
}

int bredr_decode_frame(const bredr_frame_t *frame, uint8_t uap, uint8_t clk6,
                       bredr_packet_t *out)
{
    if (!frame || !out)
        return -1;

    memset(out, 0, sizeof(*out));
    out->phy = frame->phy;
    out->status = BREDR_DECODE_RAW_ONLY;
    out->limit = BREDR_DECODE_LIMIT_NONE;
    out->family = BREDR_PAYLOAD_FAMILY_NONE;
    out->air_payload_bytes = (uint16_t)bredr_frame_air_payload_bytes(frame);

    if (!frame->has_header)
    {
        out->limit = BREDR_DECODE_LIMIT_NO_HEADER;
        return -1;
    }
    if (bredr_header_decode(frame, clk6, BREDR_HEADER_FEC_TOLERANT, &out->header) < 0 ||
        bredr_header_uap(&out->header) != uap)
    {
        out->limit = BREDR_DECODE_LIMIT_HEC_FAILED;
        return -1;
    }
    out->header.hec_ok = 1u;

    uint8_t type = out->header.type;
    const bredr_type_info_t *info = bredr_type_info(type);
    out->family = info->family;
    out->status = BREDR_DECODE_FAMILY_ONLY;

    /* EDR: the payload is DPSK, which the GFSK bits cannot carry. */
    out->phy = bredr_phy_for_type(frame->phy, type);
    if (bredr_phy_is_edr(out->phy))
    {
        out->family = s_edr_type[type & 0x0Fu].family;
        out->limit = BREDR_DECODE_LIMIT_EDR_PAYLOAD;
        return 0;
    }

    uint8_t payload[BREDR_MAX_AIR_PAYLOAD_BYTES];
    bool full;
    switch (info->family)
    {
    case BREDR_PAYLOAD_FAMILY_CONTROL:
        out->status = BREDR_DECODE_FULL_PAYLOAD;
        return 0;

    case BREDR_PAYLOAD_FAMILY_ACL:
        out->decoded_payload_bytes = (uint16_t)decode_air_payload(
            frame, info, clk6, payload, sizeof(payload));
        full = parse_acl_payload(payload, out->decoded_payload_bytes, info,
                                 uap, &out->payload.acl, &out->limit);
        break;

    case BREDR_PAYLOAD_FAMILY_SCO:
    case BREDR_PAYLOAD_FAMILY_ESCO:
        out->decoded_payload_bytes = (uint16_t)decode_air_payload(
            frame, info, clk6, payload, sizeof(payload));
        full = parse_sync_payload(payload, out->decoded_payload_bytes, type,
                                  info, uap, &out->payload.sync, &out->family,
                                  &out->limit);
        if (full)
            out->decoded_payload_bytes = (uint16_t)(
                out->payload.sync.payload_bytes +
                (out->payload.sync.has_crc ? BREDR_CRC_BYTES : 0u));
        break;

    case BREDR_PAYLOAD_FAMILY_FHS:
        out->limit = BREDR_DECODE_LIMIT_UNSUPPORTED_PAYLOAD_CODING;
        return 0;

    default:
        out->limit = BREDR_DECODE_LIMIT_UNSUPPORTED_PACKET_TYPE;
        return 0;
    }

    out->status = full ? BREDR_DECODE_FULL_PAYLOAD : BREDR_DECODE_PARTIAL_PAYLOAD;
    return 0;
}

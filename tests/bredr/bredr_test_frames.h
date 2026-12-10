/**
 * @file bredr_test_frames.h
 * @brief Synthetic BR/EDR frame builders for tests: HEC search, whitened
 *        1/3-FEC headers, a (15,10) 2/3-FEC encoder, and ACL frames (DH*
 *        unprotected, DM* FEC-coded) with a UAP-seeded CRC.
 */
#ifndef BREDR_TEST_FRAMES_H
#define BREDR_TEST_FRAMES_H

#include <stdint.h>
#include <string.h>

#include "bredr_codec.h"
#include "bt_bits.h"

/* HEC for 10 header bits under @p uap (inverse of the UAP-from-HEC decode). */
static inline uint8_t test_find_hec(uint16_t data, uint8_t uap)
{
    for (unsigned int hec = 0; hec < 256u; hec++)
        if (bredr_decode_uap_from_hec(data, (uint8_t)hec) == uap)
            return (uint8_t)hec;
    return 0u;
}

/* A whitened, 1/3-FEC encoded raw header. */
static inline uint64_t test_encode_header(uint8_t lt, uint8_t type, uint8_t flow,
                                          uint8_t arqn, uint8_t seqn,
                                          uint8_t uap, uint8_t clk6)
{
    uint16_t data = (uint16_t)(lt | (type << 3) | (flow << 7) | (arqn << 8) |
                               (seqn << 9));
    uint32_t bits = data | ((uint32_t)test_find_hec(data, uap) << 10);
    uint8_t plain[3] = {(uint8_t)bits, (uint8_t)(bits >> 8), (uint8_t)(bits >> 16)};
    uint8_t white[3];
    bredr_whiten(plain, BREDR_HEADER_BITS, clk6, 0u, white, sizeof(white));

    uint64_t raw = 0u;
    for (unsigned int k = 0; k < BREDR_HEADER_BITS; k++)
        if (bt_bit_get(white, k))
            raw |= 7ull << (3u * k);
    return raw;
}

/* (15,10) shortened-Hamming encode, matching bredr_fec_decode_2_3: data in
 * codeword bits 0-9, the 5 parity bits (found by search) in 10-14. Input is
 * padded with zeros to whole 10-bit blocks. Returns the encoded bit count. */
static inline unsigned int test_fec_2_3_encode(const uint8_t *in, unsigned int in_bits,
                                               uint8_t *out, size_t out_bytes)
{
    unsigned int blocks = (in_bits + 9u) / 10u;
    memset(out, 0, out_bytes);
    for (unsigned int b = 0; b < blocks; b++)
    {
        uint16_t data = 0u;
        for (unsigned int i = 0; i < 10u; i++)
        {
            unsigned int pos = b * 10u + i;
            if (pos < in_bits && bt_bit_get(in, pos))
                data |= (uint16_t)(1u << i);
        }
        uint16_t cw = data;
        for (uint16_t p = 0; p < 32u; p++)
        {
            cw = (uint16_t)(data | (p << 10));
            uint8_t out_bits[2] = {(uint8_t)cw, (uint8_t)(cw >> 8)};
            uint8_t dec[2];
            unsigned int nb = 0u;
            if (bredr_fec_decode_2_3(out_bits, 15u, dec, &nb) == 0)
                break;
        }
        for (unsigned int i = 0; i < 15u; i++)
            bt_bit_or(out, b * 15u + i, (uint8_t)((cw >> i) & 1u));
    }
    return blocks * 15u;
}

/* An ACL frame of @p type (single- or multi-slot header per the type table)
 * carrying @p user bytes plus a CRC seeded with @p uap; @p crc_xor corrupts
 * the CRC (e.g. to mimic an encrypted link). DM types are 2/3-FEC coded. */
static inline void test_build_acl_frame(bredr_frame_t *f, uint8_t type,
                                        uint8_t lt, uint8_t uap, uint8_t clk6,
                                        const uint8_t *user, unsigned int len,
                                        uint16_t crc_xor)
{
    const bredr_type_info_t *info = bredr_type_info(type);
    memset(f, 0, sizeof(*f));
    f->phy = RECEIVER_PHY_BR;
    f->has_header = 1u;
    f->header_raw = test_encode_header(lt, type, 1u, 0u, 1u, uap, clk6);

    uint8_t payload[BREDR_MAX_AIR_PAYLOAD_BYTES] = {0};
    unsigned int hdr = info->acl_header_bytes;
    payload[0] = (uint8_t)(2u | (1u << 2) | ((len & 0x1Fu) << 3)); /* L2CAP start, flow */
    if (hdr == 2u)
        payload[1] = (uint8_t)(len >> 5);
    memcpy(&payload[hdr], user, len);
    uint16_t crc = (uint16_t)(bredr_payload_crc(payload, (hdr + len) * 8u, uap) ^ crc_xor);
    payload[hdr + len] = (uint8_t)crc;
    payload[hdr + len + 1u] = (uint8_t)(crc >> 8);

    unsigned int bits = (hdr + len + BREDR_CRC_BYTES) * 8u;
    if (info->fec == BREDR_FEC_MODE_2_3)
    {
        uint8_t white[BREDR_MAX_AIR_PAYLOAD_BYTES];
        bredr_whiten(payload, bits, clk6, BREDR_PAYLOAD_WHITENING_OFFSET,
                     white, sizeof(white));
        f->air_payload_bits = (uint16_t)test_fec_2_3_encode(
            white, bits, f->air_payload, sizeof(f->air_payload));
    }
    else
    {
        bredr_whiten(payload, bits, clk6, BREDR_PAYLOAD_WHITENING_OFFSET,
                     f->air_payload, sizeof(f->air_payload));
        f->air_payload_bits = (uint16_t)bits;
    }
}

#endif /* BREDR_TEST_FRAMES_H */

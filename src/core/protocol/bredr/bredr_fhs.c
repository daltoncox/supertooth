/**
 * @file bredr_fhs.c
 * @brief FHS payload extraction (see bredr_fhs.h).
 */

#include "bredr_fhs.h"

#include <string.h>

#include "bredr_codec.h"

/* Field offsets in air (LSB-first) bit order. */
#define FHS_PARITY_BIT   0u   /* 34 */
#define FHS_LAP_BIT      34u  /* 24 */
#define FHS_UAP_BIT      64u  /* 8  (after EIR, undefined, SR, SP) */
#define FHS_NAP_BIT      72u  /* 16 */
#define FHS_COD_BIT      88u  /* 24 */
#define FHS_LTADDR_BIT   112u /* 3  */
#define FHS_CLK_BIT      115u /* 26 */
#define FHS_PARITY_MASK  ((1ull << 34) - 1u)
/* 2/3 FEC: 20 bytes (data + CRC) in 16 codewords of 15 bits. */
#define FHS_BYTES        (BREDR_FHS_DATA_BYTES + BREDR_CRC_BYTES)
#define FHS_AIR_BITS     240u

static uint64_t get_bits(const uint8_t *d, unsigned int start, unsigned int n)
{
    uint64_t v = 0u;
    for (unsigned int i = 0; i < n; i++)
    {
        unsigned int b = start + i;
        v |= (uint64_t)((d[b / 8u] >> (b % 8u)) & 1u) << i;
    }
    return v;
}

static void put_bits(uint8_t *d, unsigned int start, unsigned int n, uint64_t v)
{
    for (unsigned int i = 0; i < n; i++)
    {
        unsigned int b = start + i;
        if ((v >> i) & 1u)
            d[b / 8u] |= (uint8_t)(1u << (b % 8u));
        else
            d[b / 8u] &= (uint8_t)~(1u << (b % 8u));
    }
}

int bredr_fhs_parse(const uint8_t data[BREDR_FHS_DATA_BYTES], bredr_fhs_t *out)
{
    if (!data || !out)
        return -1;
    bredr_fhs_t f;
    f.lap = (uint32_t)get_bits(data, FHS_LAP_BIT, 24);
    f.uap = (uint8_t)get_bits(data, FHS_UAP_BIT, 8);
    f.nap = (uint16_t)get_bits(data, FHS_NAP_BIT, 16);
    f.cod = (uint32_t)get_bits(data, FHS_COD_BIT, 24);
    f.lt_addr = (uint8_t)get_bits(data, FHS_LTADDR_BIT, 3);
    f.clk27_2 = (uint32_t)get_bits(data, FHS_CLK_BIT, 26);
    /* The parity field is the sender's sync-word parity: a free check that
     * the bits (and our field layout) are right. */
    uint64_t parity = get_bits(data, FHS_PARITY_BIT, 34);
    if (parity != (bredr_gen_syncword(f.lap) & FHS_PARITY_MASK))
        return -1;
    *out = f;
    return 0;
}

void bredr_fhs_pack(const bredr_fhs_t *f, uint8_t data[BREDR_FHS_DATA_BYTES])
{
    memset(data, 0, BREDR_FHS_DATA_BYTES);
    put_bits(data, FHS_PARITY_BIT, 34, bredr_gen_syncword(f->lap) & FHS_PARITY_MASK);
    put_bits(data, FHS_LAP_BIT, 24, f->lap);
    put_bits(data, FHS_UAP_BIT, 8, f->uap);
    put_bits(data, FHS_NAP_BIT, 16, f->nap);
    put_bits(data, FHS_COD_BIT, 24, f->cod);
    put_bits(data, FHS_LTADDR_BIT, 3, f->lt_addr);
    put_bits(data, FHS_CLK_BIT, 26, f->clk27_2);
}

/* Payload under whitening key @p key: CRC and parity checked. */
static int try_payload(const uint8_t *corrected, unsigned int corrected_bits,
                       uint8_t key, uint8_t uap, bredr_fhs_t *out)
{
    uint8_t payload[FHS_BYTES];
    bredr_whiten(corrected, corrected_bits, key, BREDR_PAYLOAD_WHITENING_OFFSET,
                 payload, sizeof(payload));
    if (!bredr_payload_crc_matches(payload, BREDR_FHS_DATA_BYTES, uap))
        return -1;
    return bredr_fhs_parse(payload, out);
}

int bredr_fhs_extract(const bredr_frame_t *frame, uint8_t uap, int clk6,
                      bredr_fhs_t *out)
{
    if (!frame || !out || frame->air_payload_bits < FHS_AIR_BITS)
        return -1;

    uint8_t corrected[FHS_BYTES + 1u];
    unsigned int corrected_bits = 0u;
    int fec_done = 0;

    const int first = clk6 >= 0 ? (clk6 & 0x3F) : 0;
    const int last = clk6 >= 0 ? (clk6 & 0x3F) : 63;
    for (int c = first; c <= last; c++)
    {
        bredr_decoded_header_t hdr;
        if (bredr_header_decode(frame, (uint8_t)c, BREDR_HEADER_FEC_STRICT, &hdr) < 0)
            return -1; /* FEC errors do not depend on the clock */
        if (hdr.type != BREDR_PT_FHS ||
            !bredr_header_hec_ok(frame, uap, (uint8_t)c, BREDR_HEADER_FEC_STRICT))
            continue;
        if (!fec_done)
        {
            if (bredr_fec_decode_2_3(frame->air_payload, FHS_AIR_BITS, corrected,
                                     &corrected_bits) < 0)
                return -1;
            fec_done = 1;
        }
        /* The header's clock first, then 32-63: response FHS packets are
         * whitened with a clock that need not match (see verify_fhs()). */
        if (try_payload(corrected, corrected_bits, (uint8_t)c, uap, out) == 0)
            return 0;
        for (int k = 32; k < 64; k++)
            if (k != c && try_payload(corrected, corrected_bits, (uint8_t)k, uap, out) == 0)
                return 0;
    }
    return -1;
}

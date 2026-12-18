/* Test-only LE Coded PHY transmitter (Core Vol 6 Part B 2.2, 3.3): builds
 * the 0/1 air symbol sequence of a whole coded packet, written
 * independently of src/core/protocol/ble/ble_coded_decoder.c so the
 * decoder is checked against the spec, not against itself.
 *
 *   preamble  '00111100' x 10
 *   block 1   AA(32) CI(2) TERM1(3) -> conv (K=4, G0=1111, G1=1011) -> S=8
 *   block 2   whitened PDU+CRC, TERM2(3) -> conv -> S=8 (CI 0) / S=2 (CI 1)
 */
#ifndef BLE_CODED_ENCODE_H
#define BLE_CODED_ENCODE_H

#include <stdint.h>
#include <string.h>

#include "ble_codec.h"
#include "bt_bits.h"

#define BCE_MAX_SYMBOLS 40000u

typedef struct {
    uint8_t sym[BCE_MAX_SYMBOLS];
    unsigned int n;
} bce_stream_t;

static inline void bce_put(bce_stream_t *s, uint8_t v)
{
    if (s->n < BCE_MAX_SYMBOLS)
        s->sym[s->n++] = v ? 1u : 0u;
}

/* Encode @p nbits info bits (LSB-first) from the zero state; three zero
 * TERM bits are appended. Each coded bit goes out pattern mapped. */
static inline void bce_block(bce_stream_t *s, const uint8_t *bits,
                             unsigned int nbits, unsigned int S)
{
    unsigned int r1 = 0, r2 = 0, r3 = 0; /* b[n-1], b[n-2], b[n-3] */
    for (unsigned int i = 0; i < nbits + 3u; i++)
    {
        unsigned int b = i < nbits ? bits[i] : 0u;
        unsigned int a0 = b ^ r1 ^ r2 ^ r3; /* G0 = 1 + D + D^2 + D^3 */
        unsigned int a1 = b ^ r2 ^ r3;      /* G1 = 1 + D^2 + D^3 */
        unsigned int coded[2] = {a0, a1};
        for (unsigned int k = 0; k < 2u; k++)
        {
            if (S == 8u)
            {
                /* 0 -> 0011, 1 -> 1100 */
                bce_put(s, coded[k]);
                bce_put(s, coded[k]);
                bce_put(s, !coded[k]);
                bce_put(s, !coded[k]);
            }
            else
                bce_put(s, coded[k]);
        }
        r3 = r2;
        r2 = r1;
        r1 = b;
    }
}

/* Whole packet: @p pdu (header + payload, not whitened) on LE channel
 * @p ch under CRCInit @p crc_init. @p S is 8 or 2. */
static inline void bce_packet(bce_stream_t *s, uint32_t aa, const uint8_t *pdu,
                              unsigned int pdu_len, uint8_t ch,
                              uint32_t crc_init, unsigned int S)
{
    static const uint8_t pre[8] = {0, 0, 1, 1, 1, 1, 0, 0};
    for (unsigned int r = 0; r < 10u; r++)
        for (unsigned int k = 0; k < 8u; k++)
            bce_put(s, pre[k]);

    uint8_t b1[34];
    for (unsigned int i = 0; i < 32u; i++)
        b1[i] = (uint8_t)((aa >> i) & 1u);
    unsigned int ci = S == 8u ? 0u : 1u;
    b1[32] = (uint8_t)(ci & 1u);
    b1[33] = (uint8_t)((ci >> 1u) & 1u);
    bce_block(s, b1, 34u, 8u);

    uint8_t air[BLE_PDU_MAX_BYTES + BLE_CRC_BYTES];
    memcpy(air, pdu, pdu_len);
    uint32_t crc = ble_crc_calc(pdu, pdu_len, crc_init) & 0xFFFFFFu;
    air[pdu_len + 0u] = bt_reverse8((uint8_t)((crc >> 16u) & 0xFFu));
    air[pdu_len + 1u] = bt_reverse8((uint8_t)((crc >> 8u) & 0xFFu));
    air[pdu_len + 2u] = bt_reverse8((uint8_t)(crc & 0xFFu));
    ble_dewhiten(air, pdu_len + BLE_CRC_BYTES, ch); /* whitening is an XOR */

    static uint8_t b2[(BLE_PDU_MAX_BYTES + BLE_CRC_BYTES) * 8u];
    unsigned int nb = (pdu_len + BLE_CRC_BYTES) * 8u;
    for (unsigned int i = 0; i < nb; i++)
        b2[i] = (uint8_t)((air[i / 8u] >> (i % 8u)) & 1u);
    bce_block(s, b2, nb, S);
}

#endif /* BLE_CODED_ENCODE_H */

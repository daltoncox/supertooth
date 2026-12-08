/**
 * @file bt_bits.h
 * @brief Bit/byte helpers shared by the BLE and BR/EDR protocol layers.
 *
 * Both protocols transmit LSB-first, so on-air bit streams are stored packed
 * LSB-first: the first received bit is bit 0 of byte 0. Multi-byte fields
 * are little-endian on air.
 */

#ifndef BT_BITS_H
#define BT_BITS_H

#include <stdint.h>
#include <string.h>

#ifdef __cplusplus
extern "C" {
#endif

/** Reverse the bit order of one byte (bit 0 <-> bit 7). */
static inline uint8_t bt_reverse8(uint8_t b)
{
    b = (uint8_t)(((b & 0xF0u) >> 4) | ((b & 0x0Fu) << 4));
    b = (uint8_t)(((b & 0xCCu) >> 2) | ((b & 0x33u) << 2));
    b = (uint8_t)(((b & 0xAAu) >> 1) | ((b & 0x55u) << 1));
    return b;
}

/** Bit @p pos of an LSB-first packed buffer. */
static inline uint8_t bt_bit_get(const uint8_t *buf, unsigned int pos)
{
    return (uint8_t)((buf[pos / 8u] >> (pos % 8u)) & 1u);
}

/** OR @p bit into bit @p pos of a packed buffer (the buffer must start
 * zeroed: a 0 bit leaves the destination untouched). */
static inline void bt_bit_or(uint8_t *buf, unsigned int pos, uint8_t bit)
{
    buf[pos / 8u] |= (uint8_t)((bit & 1u) << (pos % 8u));
}

/** Read @p count (<= 32) bits starting at @p offset as an LSB-first value. */
static inline uint32_t bt_bits_read(const uint8_t *buf, unsigned int offset,
                                    unsigned int count)
{
    uint32_t value = 0u;
    for (unsigned int i = 0u; i < count; i++)
        value |= (uint32_t)bt_bit_get(buf, offset + i) << i;
    return value;
}

/** Copy @p count bits starting at @p offset of @p src to the start of
 * @p dst (whose ceil(count/8) bytes are zeroed first). */
static inline void bt_bits_copy(const uint8_t *src, unsigned int offset,
                                unsigned int count, uint8_t *dst)
{
    memset(dst, 0, (count + 7u) / 8u);
    for (unsigned int i = 0u; i < count; i++)
        bt_bit_or(dst, i, bt_bit_get(src, offset + i));
}

/** Number of set bits. */
static inline unsigned int bt_popcount64(uint64_t x)
{
    return (unsigned int)__builtin_popcountll(x);
}

/* Little-endian field reads. */
static inline uint16_t bt_le16(const uint8_t *p)
{
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static inline uint32_t bt_le24(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16);
}

static inline uint32_t bt_le32(const uint8_t *p)
{
    return bt_le24(p) | ((uint32_t)p[3] << 24);
}

/**
 * Convert a radio sample index to ticks of a @p tick_hz clock, rounding to
 * the nearest tick (e.g. tick_hz 1600 = the 625 us BR/EDR slot clock).
 * Returns 0 for an unknown (zero) sample rate.
 */
static inline uint32_t bt_sample_to_ticks(uint64_t sample_index,
                                          uint32_t sample_rate_hz,
                                          uint32_t tick_hz)
{
    if (sample_rate_hz == 0u)
        return 0u;
    return (uint32_t)((sample_index * tick_hz + sample_rate_hz / 2u) /
                      sample_rate_hz);
}

#ifdef __cplusplus
}
#endif

#endif /* BT_BITS_H */

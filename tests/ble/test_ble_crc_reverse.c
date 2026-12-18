/* CRCInit recovery (reverse-CRC) tests.
 *
 * The BLE CRC is affine in its init: crc(M, I) = A(M) ^ T*I. For 2-byte
 * messages (0-length LL data PDUs), ble_crc_reverse_init_len2() must invert
 * the transform exactly for every (header, init) pair.
 */
#include <stdio.h>
#include <stdint.h>

#include "ble_codec.h"
#include "bt_bits.h"
#include "test_assert.h"

static uint32_t prng_state = 0x12345678u;

static uint32_t prng(void)
{
    uint32_t x = prng_state;
    x ^= x << 13u;
    x ^= x >> 17u;
    x ^= x << 5u;
    prng_state = x ? x : 1u;
    return prng_state;
}

int main(void)
{
    /* Fixed vectors. */
    {
        const uint8_t header[2] = {0x00u, 0x00u};
        uint32_t crc = ble_crc_calc(header, 2u, 0u);
        TEST_ASSERT(ble_crc_reverse_init_len2(header, crc) == 0u);
    }
    {
        const uint8_t header[2] = {0xA5u, 0x3Cu};
        uint32_t crc = ble_crc_calc(header, 2u, 0xFFFFFFu);
        TEST_ASSERT(ble_crc_reverse_init_len2(header, crc) == 0xFFFFFFu);
    }
    {
        const uint8_t header[2] = {0x11u, 0x22u};
        uint32_t crc = ble_crc_calc(header, 2u, 0x555555u);
        TEST_ASSERT(ble_crc_reverse_init_len2(header, crc) == 0x555555u);
    }

    /* Round-trip over randomized (header, init) pairs. */
    for (unsigned int i = 0; i < 2000u; i++)
    {
        uint8_t header[2];
        header[0] = (uint8_t)(prng() & 0xFFu);
        header[1] = (uint8_t)(prng() & 0xFFu);
        uint32_t init = prng() & 0xFFFFFFu;

        uint32_t crc = ble_crc_calc(header, 2u, init);
        uint32_t recovered = ble_crc_reverse_init_len2(header, crc);
        if (recovered != init)
        {
            printf("FAIL roundtrip hdr=%02X%02X init=%06X got %06X\n",
                   header[0], header[1], init, recovered);
            g_failures++;
        }
    }

    /* Through the air-byte path: CRC as bit-reversed air bytes, extracted,
     * then reversed — the full chain the framer uses. */
    for (unsigned int i = 0; i < 500u; i++)
    {
        uint8_t header[2];
        header[0] = (uint8_t)(prng() & 0xFFu);
        header[1] = (uint8_t)(prng() & 0xFFu);
        uint32_t init = prng() & 0xFFFFFFu;

        uint32_t crc = ble_crc_calc(header, 2u, init);
        uint8_t air_crc[3];
        air_crc[0] = bt_reverse8((uint8_t)((crc >> 16u) & 0xFFu));
        air_crc[1] = bt_reverse8((uint8_t)((crc >> 8u) & 0xFFu));
        air_crc[2] = bt_reverse8((uint8_t)(crc & 0xFFu));

        uint32_t rx_crc = ble_extract_crc(air_crc);
        TEST_ASSERT(rx_crc == (crc & 0xFFFFFFu));
        TEST_ASSERT(ble_crc_reverse_init_len2(header, rx_crc) == init);
    }

    /* Generic reversal: any length, agrees with len2 for 2-byte PDUs. */
    for (unsigned int i = 0; i < 3000u; i++)
    {
        uint8_t pdu[257];
        unsigned int len = 2u + (prng() % 256u);
        for (unsigned int b = 0; b < len; b++)
            pdu[b] = (uint8_t)(prng() & 0xFFu);
        uint32_t init = prng() & 0xFFFFFFu;
        uint32_t crc = ble_crc_calc(pdu, len, init);
        uint32_t got = ble_crc_reverse_init(pdu, len, crc);
        if (got != init)
        {
            printf("FAIL generic len=%u init=%06X got %06X\n", len, init, got);
            g_failures++;
        }
        if (len == 2u)
            TEST_ASSERT(ble_crc_reverse_init_len2(pdu, crc) == got);
    }
    {
        const uint8_t hdr[2] = {0x5Au, 0x00u};
        uint32_t crc = ble_crc_calc(hdr, 2u, 0x123456u);
        TEST_ASSERT(ble_crc_reverse_init(hdr, 2u, crc) == 0x123456u);
        TEST_ASSERT(ble_crc_reverse_init_len2(hdr, crc) == 0x123456u);
    }

    return test_finish("test_ble_crc_reverse");
}

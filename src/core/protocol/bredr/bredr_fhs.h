/**
 * @file bredr_fhs.h
 * @brief FHS payload fields (Core Vol 2 Part B 6.5.1.4): the sender's full
 *        BD_ADDR (LAP, UAP and the NAP no other packet carries), its Class
 *        of Device, LT_ADDR and clock.
 *
 * FHS packets appear in inquiry responses, page responses and role
 * switches. Extraction is CRC-gated and cross-checked against the parity
 * field (the sync-word parity of the carried LAP), so a mis-decode never
 * yields an address.
 */
#ifndef BREDR_FHS_H
#define BREDR_FHS_H

#include <stdint.h>

#include "bredr_bitstream_decoder.h"

#ifdef __cplusplus
extern "C" {
#endif

/** FHS data bytes ahead of the CRC (144 bits). */
#define BREDR_FHS_DATA_BYTES 18u

typedef struct {
    uint32_t lap;
    uint8_t uap;
    uint16_t nap;
    uint32_t cod;      /**< Class of Device (24 bits) */
    uint8_t lt_addr;
    uint32_t clk27_2;  /**< sender's CLK27-2 */
} bredr_fhs_t;

/** Parse dewhitened FHS data bytes (LSB-first air order). Returns 0 when
 *  the parity field matches the carried LAP's sync word, -1 otherwise. */
int bredr_fhs_parse(const uint8_t data[BREDR_FHS_DATA_BYTES], bredr_fhs_t *out);

/** Pack @p f into FHS data bytes (parity derived from the LAP); the inverse
 *  of bredr_fhs_parse(), for tests. */
void bredr_fhs_pack(const bredr_fhs_t *f, uint8_t data[BREDR_FHS_DATA_BYTES]);

/**
 * Decode @p frame as an FHS on an access code whose UAP (CRC/HEC seed) is
 * @p uap: under CLK1-6 @p clk6, or every CLK1-6 when @p clk6 < 0 (inquiry
 * and page responses, unknown clocks). Returns 0 and fills @p out on a
 * CRC- and parity-valid FHS, -1 otherwise. Cheap for non-FHS frames.
 */
int bredr_fhs_extract(const bredr_frame_t *frame, uint8_t uap, int clk6,
                      bredr_fhs_t *out);

#ifdef __cplusplus
}
#endif

#endif /* BREDR_FHS_H */

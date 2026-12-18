/**
 * @file bredr_display.h
 * @brief BR/EDR presentation helpers shared by the CLI and the GUI backend.
 */

#ifndef BREDR_DISPLAY_H
#define BREDR_DISPLAY_H

#include <stddef.h>
#include <stdint.h>

#include "bredr_bitstream_decoder.h"
#include "bredr_codec.h"
#include "device_models.h"
#include "receive_event_models.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Decode @p frame with the UAP and CLK1-6 tracked for its connection.
 *
 * @p out is always filled. Without a connection that has both a UAP and a
 * clock, nothing is decoded and out->limit is MISSING_CONTEXT (for frames
 * with a header).
 *
 * @return 0 when the header decoded (see bredr_decode_frame), -1 otherwise.
 */
int bredr_decode_with_connection(const bredr_frame_t *frame,
                                 const bredr_connection_snapshot_t *conn,
                                 const rx_metadata_t *meta,
                                 bredr_packet_t *out);

/**
 * @brief Source/destination labels for a decoded packet.
 *
 * The central transmits in even slots (CLK1 == 0); the peripheral is named by
 * LT_ADDR ("Broadcast" for 0).
 */
void bredr_format_direction(const bredr_decoded_header_t *hdr, uint8_t clk6,
                            char *src, size_t src_len,
                            char *dst, size_t dst_len);

/** AFH map as 79 characters, one per RF channel 0..78: '#' used, '.'
 *  unused, '?' unknown (@p cap >= 80). */
void bredr_format_afh_map(const bredr_connection_snapshot_t *conn, char *out,
                          size_t cap);

/** Full piconet clock column: "0x" + 7 hex digits of CLK27-0 (CLK0 = 0)
 *  once locked, "solving" while the hop search runs, else "--". */
void bredr_format_clock(const bredr_connection_snapshot_t *conn, char *out,
                        size_t cap);

/** Header packets per PHY, e.g. "BR 120, EDR 2M 4, EDR 3M 845" (+ "EDR n"
 *  for EDR of unknown rate, "? n" for unclassified); "--" before any
 *  header packet. */
void bredr_format_phy_mix(const bredr_connection_snapshot_t *conn, char *out,
                          size_t cap);

/** Print the multi-line packet report used by the CLI full view. */
void bredr_print_packet_details(const bredr_frame_t *frame,
                                const bredr_connection_snapshot_t *conn,
                                const rx_metadata_t *meta);

#ifdef __cplusplus
}
#endif

#endif /* BREDR_DISPLAY_H */

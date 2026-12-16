/**
 * @file ble_display.h
 * @brief Human-readable BLE packet printing (CLI full view) and name tables.
 */

#ifndef BLE_DISPLAY_H
#define BLE_DISPLAY_H

#include <stdint.h>

#include "ble_codec.h"

#ifdef __cplusplus
extern "C" {
#endif

/** Short advertising PDU type name ("ADV_IND", ...). */
const char *ble_pdu_type_name(uint8_t pdu_type);
/** Descriptive advertising PDU type ("Connectable Undirected Advertising"). */
const char *ble_pdu_type_desc(uint8_t pdu_type);
/** Data PDU LLID name ("START", "CONT", "CTRL", "RFU"). */
const char *ble_llid_name(uint8_t llid);

/** "1M 12, 2M 340" from a connection snapshot's per-PHY packet counts
 *  ("--" when none). */
void ble_format_phy_mix(const unsigned long phy_packets[4], char *out,
                        size_t cap);

/** Print every decoded field of @p pkt to stdout. */
void ble_print_packet(const ble_packet_t *pkt);

#ifdef __cplusplus
}
#endif

#endif /* BLE_DISPLAY_H */

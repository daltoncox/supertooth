/**
 * @file hci_inquiry.h
 * @brief BR/EDR Inquiry (General Inquiry Access Code) over a raw HCI socket:
 *        find discoverable devices and their full BD_ADDR, Class of Device,
 *        RSSI and (from the Extended Inquiry Response) name.
 *
 * Inquiry, Inquiry Cancel and the inquiry result events are on the kernel's
 * unprivileged HCI whitelist, so this needs no CAP_NET_RAW. Parsing is pure
 * (shared with the tests).
 */
#ifndef HCI_INQUIRY_H
#define HCI_INQUIRY_H

#include <stddef.h>
#include <stdint.h>

#include "hci_raw.h"

#ifdef __cplusplus
extern "C" {
#endif

/** General Inquiry Access Code LAP. */
#define HCI_INQUIRY_GIAC 0x9E8B33u
/** Inquiry length unit (1.28 s), and the spec's recommended length for
 *  finding every device in range (8 units = 10.24 s). */
#define HCI_INQUIRY_UNIT_MS 1280
#define HCI_INQUIRY_DEFAULT_LENGTH 8u
#define HCI_INQUIRY_MAX_LENGTH 0x30u

/** Most results one event carries (the field is one byte, events hold
 *  at most 255 parameter bytes / 14 per result). */
#define HCI_INQUIRY_MAX_PER_EVENT 18u

/** Inquiry modes (Write Inquiry Mode): results carry RSSI from 1, EIR
 *  (the name) only in 2. Read is unprivileged, write needs CAP_NET_RAW. */
#define HCI_OP_READ_INQUIRY_MODE  0x0C44u
#define HCI_OP_WRITE_INQUIRY_MODE 0x0C45u
#define HCI_INQUIRY_MODE_STANDARD 0u
#define HCI_INQUIRY_MODE_RSSI     1u
#define HCI_INQUIRY_MODE_EXTENDED 2u

/** EIR data types this reads. */
#define HCI_EIR_NAME_SHORT    0x08u
#define HCI_EIR_NAME_COMPLETE 0x09u
#define HCI_EIR_TX_POWER      0x0Au

typedef struct {
    hci_bdaddr_t bdaddr;
    uint32_t cod;              /**< Class of Device (24 bits) */
    uint16_t clock_offset;     /**< bits 14..0 of CLKN16-2 offset */
    uint8_t pscan_rep_mode;
    int8_t rssi;
    uint8_t rssi_valid;        /**< 0x22 / 0x2F results only */
    int8_t tx_power;
    uint8_t tx_power_valid;    /**< EIR Tx Power Level present */
    uint8_t name_valid;        /**< EIR carried a name */
    uint8_t name_complete;     /**< ...the complete one (not shortened) */
    char name[HCI_NAME_MAX + 1u];
} hci_inquiry_result_t;

/**
 * Parse an inquiry result event's parameters (event code @p code: Inquiry
 * Result, Inquiry Result with RSSI or Extended Inquiry Result) into up to
 * @p max results. Returns the number parsed (0 for other events or
 * malformed ones).
 */
size_t hci_inquiry_parse(uint8_t code, const uint8_t *params, size_t len,
                         hci_inquiry_result_t *out, size_t max);

/** Walk EIR data: name (complete preferred over short) and Tx power into
 *  @p r. Stops at the first zero-length structure or at the end. */
void hci_eir_parse(const uint8_t *eir, size_t len, hci_inquiry_result_t *r);

typedef void (*hci_inquiry_result_fn)(void *user, const hci_inquiry_result_t *r);

/**
 * Run one inquiry of @p length x 1.28 s (1..0x30) on @p fd, calling @p cb
 * for every response as it arrives (a device may answer more than once).
 * @p cancelled (optional) is polled about every 100 ms; when it returns
 * nonzero the inquiry is cancelled and *@p was_cancelled (optional) set.
 * Returns 0 when the inquiry ran (to completion or cancelled), otherwise the
 * controller status (e.g. 0x0C Command Disallowed: another inquiry, such as
 * bluetoothd's discovery, is running), HCI_STATUS_LOCAL_TIMEOUT or
 * HCI_STATUS_LOCAL_IO.
 */
uint8_t hci_inquiry_run(int fd, uint8_t length, int (*cancelled)(void *user),
                        void *cancel_user, hci_inquiry_result_fn cb, void *cb_user,
                        int *was_cancelled);

/** The adapter's inquiry mode (HCI_INQUIRY_MODE_*), or -1 on error. */
int hci_read_inquiry_mode(int fd);

/** Set the inquiry mode (privileged socket). Returns the controller status
 *  (0 = done), HCI_STATUS_LOCAL_TIMEOUT or HCI_STATUS_LOCAL_IO. */
uint8_t hci_write_inquiry_mode(int fd, uint8_t mode);

#ifdef __cplusplus
}
#endif

#endif /* HCI_INQUIRY_H */

/**
 * @file birriasdr.h
 * @brief BirriaSDR receiver backend (MT7921AU USB Wi-Fi dongle as an SDR).
 *
 * Device ids are USB port paths ("8-1"; elsewhere "usb<bus>.<addr>"): the
 * MT7921AU's serial number is a constant. The dongle stays a normal Wi-Fi /
 * Bluetooth card until a session opens it. On Linux, open() then has
 * supertooth-radio-helper (pkexec) unbind mt7921u/btusb, and close() binds
 * them again; the helper also does so if the session dies. 10/20/40/80 Msps
 * only (birria_stream.h); gaps inside the device are counted and the sample
 * clock is advanced by wall time across them.
 */
#ifndef BIRRIASDR_RADIO_H
#define BIRRIASDR_RADIO_H

#include <stdbool.h>
#include <stddef.h>

#include "radio_common.h"

int birriasdr_radio_open(void **out_device, const char *device_id,
                         sample_dispatcher_t *dispatcher, int debug_enabled);
int birriasdr_radio_configure(void *device, const radio_stream_config_t *config);
int birriasdr_radio_start_rx(void *device);
int birriasdr_radio_stop_rx(void *device);
void birriasdr_radio_close(void *device);

/** Enumerate dongles by id (driver-bound ones included: nothing is claimed). */
int birriasdr_list_devices(char ***out_identifiers, size_t *out_count);

#endif /* BIRRIASDR_RADIO_H */

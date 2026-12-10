/**
 * @file app_active_info.h
 * @brief CLI output for Active Info Collection: the adapter list (bare
 *        --hci) and the per-central info block printed when new remote
 *        info arrives.
 */
#ifndef APP_ACTIVE_INFO_H
#define APP_ACTIVE_INFO_H

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

#include "device_models.h"

#ifdef __cplusplus
extern "C" {
#endif

/** Print the local Bluetooth adapters; returns EXIT_SUCCESS/EXIT_FAILURE. */
int app_print_hci_adapters(void);

/**
 * Print the central's info block to @p out when it changed since the last
 * call for that LAP/UAP (new fields collected, or collection finished).
 * Call from one thread (the session's remote-info callback) under the
 * output lock. Returns whether anything was printed.
 */
bool app_active_info_report(FILE *out, uint32_t lap, uint8_t uap,
                            const bredr_remote_info_t *ri);

/** Print the central's info block unconditionally. */
void app_active_info_print(FILE *out, uint32_t lap, uint8_t uap,
                           const bredr_remote_info_t *ri);

#ifdef __cplusplus
}
#endif

#endif /* APP_ACTIVE_INFO_H */

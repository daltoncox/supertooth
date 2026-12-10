/**
 * @file app_active_info.h
 * @brief CLI output for Active Info Collection: the adapter list (bare
 *        --hci) and the per-central info block printed when new remote
 *        info arrives.
 */
#ifndef APP_ACTIVE_INFO_H
#define APP_ACTIVE_INFO_H

#include <stdbool.h>
#include <stdio.h>

#include "device_models.h"

#ifdef __cplusplus
extern "C" {
#endif

/** Print the local Bluetooth adapters; returns EXIT_SUCCESS/EXIT_FAILURE. */
int app_print_hci_adapters(void);

/**
 * Print @p c's remote info block to @p out when it changed since the last
 * call for that LAP (new fields collected, or collection finished). Call
 * from one thread (the BR/EDR callback) under the output lock. Returns
 * whether anything was printed.
 */
bool app_active_info_report(FILE *out, const bredr_connection_snapshot_t *c);

/** Print @p c's remote info block unconditionally. */
void app_active_info_print(FILE *out, const bredr_connection_snapshot_t *c);

#ifdef __cplusplus
}
#endif

#endif /* APP_ACTIVE_INFO_H */

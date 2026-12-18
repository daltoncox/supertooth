/**
 * @file service/device_records.h
 * @brief Flatten a session's registries into device-list records
 *        (models/device_record.h), in device-list display order.
 *
 * One record per row of the device list: BR/EDR piconets with their
 * Central / LT_ADDR members directly below them, BR/EDR inquiry and
 * discoverable rows, LE advertisers and LE connections. Rows follow the
 * list's default Identifier order (protocol, then each piconet contiguous,
 * then type and identifier), the same order the CLI device table uses.
 */
#ifndef DEVICE_RECORDS_H
#define DEVICE_RECORDS_H

#include <stddef.h>

#include "device_record.h"
#include "session.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * Snapshot every device-list row of @p session into a new array (free()
 * it). Reads the registries, so call it while the session runs or from a
 * session_set_teardown_cb() hook: session_run() frees them before it
 * returns. Returns NULL with *count = 0 when there are no rows or memory
 * runs out.
 */
device_record_t *device_records_snapshot(const session_t *session, size_t *count);

/** Sort @p n records into device-list display order (done by
 *  device_records_snapshot(); exposed for tests). */
void device_records_sort(device_record_t *recs, size_t n);

#ifdef __cplusplus
}
#endif

#endif /* DEVICE_RECORDS_H */

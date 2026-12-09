/**
 * @file ble_registry.h
 * @brief BLE registry: sole owner of connection + device tables.
 *
 * Sole owner of BLE connection + device tables. One registry owns:
 *   - conns[]   : dynamic AA-keyed connections (CRCInit recovery link +
 *                 stable ids + RSSI + timestamps). Grows dynamically; LRU
 *                 victim eviction preserves confirmed connections.
 *   - devices[] : dynamic advertiser rows; a CONNECT_IND links a
 *                 connection to its two peers' rows.
 *   - pending   : static bounded tally (1024) of first-sight AAs so one-off
 *                 junk never allocates a connection slot. No heap is touched
 *                 on the junk path, by design: LE processors emit thousands
 *                 of false positives per second.
 *
 * Threading: single internal mutex. The collector thread calls
 * ble_registry_submit(); the poll thread calls get_connections/get_devices.
 * Getters are pure reads (ids and linkage are assigned at ingest).
 */

#ifndef BLE_REGISTRY_H
#define BLE_REGISTRY_H

#include "packet_rate.h"
#include <stddef.h>
#include <stdint.h>
#include <pthread.h>

#include "ble_codec.h"
#include "receive_event_models.h"
#include "device_models.h"
#include "registry_util.h"
#include "rssi_tracker.h"

#ifdef __cplusplus
extern "C" {
#endif

/** Initial capacity of the dynamic connections table. */
#define BLE_REGISTRY_CONNS_INIT_CAP 16u
/** Initial capacity of the dynamic devices table. */
#define BLE_REGISTRY_DEVICES_INIT_CAP 16u
/** Hard ceiling for the connections table (then LRU-evict). */
#define BLE_REGISTRY_CONNS_MAX 512u
/** First-sight AA tally capacity. */
#define BLE_REGISTRY_PENDING_CAP 1024u
/** CRCInit candidates kept per access address (dedup, FIFO). */
#define BLE_REGISTRY_MAX_CANDIDATES 4u
/** Frames an AA must accumulate before it earns a connection slot. */
#define BLE_REGISTRY_PROMOTE_THRESHOLD 3u

typedef enum {
    BLE_CONNECTION_COLLECTING = 0,
    BLE_CONNECTION_CONFIRMED = 1,
} ble_connection_state_t;

typedef struct {
    int enforce_crc;            /**< drop CRC-failing adv frames; hide unconfirmed conns. */
} ble_registry_config_t;

/** CRCInit recovery state for one access address. */
typedef struct {
    uint32_t access_address;
    ble_connection_state_t state;
    uint32_t crc_init;          /**< valid when state == CONFIRMED. */
    uint32_t candidates[BLE_REGISTRY_MAX_CANDIDATES];
    unsigned int candidate_count;
    unsigned long packets_seen;
    unsigned long packets_accepted;
    uint64_t last_used_seq;     /**< LRU clock. */
} ble_crc_recovery_t;

/** One AA-keyed connection: CRCInit recovery + presentation state. */
typedef struct {
    ble_crc_recovery_t link;
    uint64_t connection_id;
    uint64_t device_id_central, device_id_peripheral;
    rssi_tracker_t rssi;        /**< data-frame RSSI. */
    uint64_t first_seen_ms, last_seen_ms;
    packet_rate_t rate;         /**< by wall-clock second */
} ble_connection_t;

/** One advertiser device row. */
typedef struct {
    uint64_t device_id;
    uint64_t adv_addr;          /**< 48-bit advertiser address. */
    char addr_type[DEVICE_ADDRTYPE_MAX];
    char name[DEVICE_NAME_MAX];
    char manufacturer[DEVICE_MANUF_MAX];
    ble_adv_info_t adv_info;    /**< merged advertised services/caps. */
    rssi_tracker_t rssi;
    uint64_t first_seen_ms, last_seen_ms;
    packet_rate_t rate;         /**< by wall-clock second */
    unsigned long total_packets;
} ble_device_entry_t;

typedef struct ble_registry {
    ble_connection_t *conns;
    size_t conns_count, conns_cap;
    uint64_t seq;               /**< connection LRU clock. */
    ble_device_entry_t *devices;
    size_t devices_count, devices_cap;
    registry_pending_t pending; /**< first-sight AA tally */
    uint64_t next_id;           /**< monotonic id allocator (starts at 1). */
    ble_registry_config_t cfg;
    pthread_mutex_t lock;
} ble_registry_t;

void ble_registry_init(ble_registry_t *r, const ble_registry_config_t *cfg);
void ble_registry_free(ble_registry_t *r);

/** Enable/disable CRC enforcement. */
void ble_registry_set_enforce_crc(ble_registry_t *r, int on);

/**
 * Ingest one BLE event: advertising frames register advertisers (+
 * CONNECT_IND linkage); data frames are CRC-gated for CRCInit recovery.
 * An accepted data frame gets frame.crc_ok = 1 and frame.crc_init set to
 * the connection's CRCInit, so ble_decode_frame() can trust it later.
 *
 * @param touched_out Optional: filled by value with the touched connection
 *                    snapshot (data frames only, zeroed otherwise).
 * @return 1 if surface-worthy (advertising, or CRC-verified data),
 *         0 if consumed for correlation only.
 */
int ble_registry_submit(ble_registry_t *r, ble_event_t *event,
                        ble_connection_snapshot_t *touched_out);

/** Fill out[] with at most max device snapshots; returns count. */
size_t ble_registry_get_devices(const ble_registry_t *r,
                                ble_device_snapshot_t *out, size_t max);

/** Fill out[] with at most max connection snapshots; returns count. */
size_t ble_registry_get_connections(const ble_registry_t *r,
                                    ble_connection_snapshot_t *out, size_t max);

#ifdef __cplusplus
}
#endif

#endif /* BLE_REGISTRY_H */

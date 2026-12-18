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
 *   - pending   : set-associative first-sight table keyed by AA (allocated
 *                 once at init) so one-off junk never allocates a connection
 *                 slot. LE processors emit thousands of false positives per
 *                 second; the table is sized so a real AA survives ~10 s of
 *                 that between sightings, and every sighting records the
 *                 CRCInit its CRC implies, so two agreeing packets confirm.
 *
 * Threading: single internal mutex. The collector thread calls
 * ble_registry_submit(); the poll thread calls get_connections/get_devices.
 * Getters are pure reads (ids and linkage are assigned at ingest).
 */

#ifndef BLE_REGISTRY_H
#define BLE_REGISTRY_H

#include "packet_rate.h"
#include <stdbool.h>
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
/** First-sight table geometry: sets x ways (LRU within a set). */
#define BLE_PENDING_SETS 32768u
#define BLE_PENDING_WAYS 4u
/** CRCInit candidates a pending AA remembers (FIFO). */
#define BLE_PENDING_CANDIDATES 2u
/** CRCInit vote candidates kept per unconfirmed connection (FIFO). */
#define BLE_REGISTRY_MAX_CANDIDATES 8u
/** AA bit-error variants remembered per link (see ble_connection_t). */
#define BLE_CONN_ALIASES 4u
/** An AA is a bit-error copy of a link with the same CRCInit when at most
 *  BLE_AA_ERROR_MAX_BITS bits differ, in any pattern, or every differing
 *  bit lies in one BLE_AA_ERROR_BURST_SPAN-bit run. */
#define BLE_AA_ERROR_MAX_BITS 6u
#define BLE_AA_ERROR_BURST_SPAN 8u
/** Shadow packets: a frame whose AA is within BLE_SHADOW_AA_BITS of a
 *  confirmed link's (but not equal) and whose CRC fails under that link's
 *  CRCInit by one error burst spanning at most BLE_SHADOW_BURST_SPAN bits
 *  of the PDU or CRC is that link's packet with bit errors. Because the CRC
 *  is linear, an error at a fixed position always implies the same wrong
 *  CRCInit, so repeats of it would otherwise "agree" and confirm a link
 *  that does not exist. */
#define BLE_SHADOW_AA_BITS 3u
#define BLE_SHADOW_BURST_SPAN 4u
/** Frames an AA must accumulate before it earns an (unconfirmed) connection
 * slot; two frames agreeing on the CRCInit promote and confirm at once. */
#define BLE_REGISTRY_PROMOTE_THRESHOLD 3u
/** An unconfirmed AA that has already carried this many frames without two
 *  agreeing needs three agreeing packets to confirm instead of two (a
 *  CONNECT_IND seed still counts as one). Junk AAs read off a periodic
 *  signal can carry thousands of frames, each compared with up to
 *  BLE_REGISTRY_MAX_CANDIDATES stored candidates: at 2^-24 per comparison
 *  two eventually agree by chance and confirm a link that does not exist.
 *  Real links nearly always agree within their first few packets. */
#define BLE_BUSY_AA_FRAMES 16u
/** Junk gate on preamble + AA demodulator quality (ble_frame_t.dev /
 * dev_cv): a data frame whose AA has no confirmed or seeded link is dropped
 * when both exceed these. Noise gives large, erratic phase steps; real
 * GFSK, even with an unusually wide deviation, gives steady ones. Tuned on
 * three capture replays (le + hybrid): accepted frames are unchanged, ~0.02 %
 * of CRC-valid frames fall inside it, and it removes 86-97 % of junk frames
 * (first-sight inserts -95 %). SUPERTOOTH_LE_FEATURES=1 logs the features. */
#define BLE_JUNK_DEV_MAX 1.2f
#define BLE_JUNK_DEV_CV_MAX 0.4f
/** Candidate source for a CONNECT_IND seed: matches any data packet. */
#define BLE_CAND_SRC_SEED UINT64_MAX

typedef enum {
    BLE_CONNECTION_COLLECTING = 0,
    BLE_CONNECTION_CONFIRMED = 1,
} ble_connection_state_t;

typedef struct {
    int enforce_crc;            /**< drop CRC-failing adv frames; hide unconfirmed conns. */
} ble_registry_config_t;

/** A CRCInit implied by one packet (or a CONNECT_IND seed). */
typedef struct {
    uint32_t crc_init;
    uint64_t src;               /**< packet sample index, or BLE_CAND_SRC_SEED */
    uint32_t content;           /**< hash of the PDU + CRC bits */
} ble_crc_candidate_t;

/** CRCInit recovery state for one access address.
 *
 * Every data PDU (empty or not) implies exactly one CRCInit (the CRC is
 * invertible in its init). Two packets with different contents implying
 * the same value confirm it (a 2^-24 coincidence on an AA that already
 * matched 32 bits); a CONNECT_IND seed counts as one of the two. The
 * contents must differ: identical packets (repeated empty PDUs) framed at
 * the same wrong bit offset give identical garbage that would "agree". */
typedef struct {
    uint32_t access_address;
    ble_connection_state_t state;
    uint32_t crc_init;          /**< valid when state == CONFIRMED. */
    ble_crc_candidate_t seed;   /**< CONNECT_IND CRCInit; pinned */
    bool has_seed;
    ble_crc_candidate_t candidates[BLE_REGISTRY_MAX_CANDIDATES];
    unsigned int candidate_count;   /**< vote candidates (excl. seed) */
    unsigned int candidate_next;    /**< FIFO slot to overwrite when full */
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
    uint64_t first_sample;      /**< capture sample of first sighting */
    uint32_t sample_rate_hz;    /**< capture rate (for confirm latency) */
    unsigned long phy_packets[4]; /**< CRC-valid packets, BLE_CONN_PHY_* */
    int last_phy;               /**< receiver_phy_t, -1 before the first */

    /** AA bit-error copies folded into this link (same CRCInit, AA within
     *  BLE_AA_ERROR_MAX_BITS bits or one BLE_AA_ERROR_BURST_SPAN burst; the
     *  CRC does not cover the AA). The link shows the AA most
     *  accepted packets carried: aa_hits for link.access_address, alias_hits
     *  for each alias; a CONNECT_IND naming an alias makes it the AA. */
    unsigned long aa_hits;
    uint32_t alias_aa[BLE_CONN_ALIASES];
    unsigned long alias_hits[BLE_CONN_ALIASES];
    unsigned int alias_count;

    /** Frames rejected as this link's shadow packets, per shadow AA. When
     *  one shadow AA carries clearly more frames than this link accepted,
     *  this link is the shadow (it confirmed first) and is removed. */
    uint64_t busy_defer_sample;   /**< capture sample of the first two-way
                                       agreement refused as busy, 0 if none */
    unsigned long busy_defer_seen;/**< link.packets_seen at that point */
    uint32_t shadow_aa[BLE_CONN_ALIASES];
    unsigned long shadow_hits[BLE_CONN_ALIASES];
    unsigned int shadow_count;
} ble_connection_t;

/** One first-sight table entry (count == 0: empty). */
typedef struct {
    uint32_t aa;
    uint32_t count;
    uint64_t seq;               /**< LRU clock */
    uint64_t first_sample;
    ble_crc_candidate_t cand[BLE_PENDING_CANDIDATES];
    uint32_t cand_count, cand_next;
} ble_pending_entry_t;

/** Connection-discovery counters (monotonic, for --debug). */
typedef struct {
    unsigned long pending_inserts;     /**< new AAs entered the table */
    unsigned long pending_evictions;   /**< live entries pushed out */
    unsigned long promoted;            /**< AAs given a connection slot */
    unsigned long confirmed_vote;      /**< confirmed by two agreeing packets */
    unsigned long confirmed_seed;      /**< confirmed against a CONNECT_IND */
    unsigned long ghost_aa_merged;     /**< AA bit-error frames folded into
                                            their confirmed link */
    unsigned long junk_gated;          /**< unknown-AA frames dropped by the
                                            BLE_JUNK_* quality gate */
    unsigned long shadow_rejected;     /**< frames dropped as a confirmed
                                            link's shadow packets */
    unsigned long shadow_removed;      /**< links removed as shadows */
    unsigned long busy_deferred;       /**< busy AAs whose two-way agreement
                                            was refused (BLE_BUSY_AA_FRAMES) */
    unsigned long confirmed_busy;      /**< of those, later confirmed by a
                                            third agreeing packet */
    double busy_delay_sum_s;           /**< refused agreement -> confirm */
    double busy_delay_max_s;
    unsigned long busy_delay_frames;   /**< frames seen in that interval */
    double confirm_latency_sum_s;      /**< first sighting -> confirm */
    double confirm_latency_max_s;
    unsigned long confirm_latency_n;
} ble_registry_stats_t;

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
    ble_pending_entry_t *pending; /**< BLE_PENDING_SETS * BLE_PENDING_WAYS */
    uint64_t pending_seq;
    ble_registry_stats_t stats;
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

/** Copy the connection-discovery counters. */
void ble_registry_get_stats(const ble_registry_t *r, ble_registry_stats_t *out);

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

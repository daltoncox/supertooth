/**
 * @file bredr_registry.h
 * @brief BR/EDR registry: sole owner of the connection and device tables.
 *
 *   - conns[]   : LAP-keyed connections (heap-allocated bredr_link_t with its
 *                 128-event queue, stable ids, idle-reset state).
 *   - devices[] : member rows materialized at ingest (the central and each
 *                 peripheral LT_ADDR seen on a connection).
 *   - pending[] : bounded tally of first-sight LAPs so one-off junk never
 *                 allocates a 60 KB link (promote_threshold 1 creates on
 *                 first sight).
 *
 * Threading: one internal mutex. The collector thread calls
 * bredr_registry_submit(); the poll thread calls the getters, which are pure
 * reads (ids are assigned at ingest).
 */

#ifndef BREDR_REGISTRY_H
#define BREDR_REGISTRY_H

#include <pthread.h>
#include <stddef.h>
#include <stdint.h>

#include "bredr_link.h"
#include "device_models.h"
#include "receive_event_models.h"
#include "registry_util.h"

#ifdef __cplusplus
extern "C" {
#endif

#define BREDR_REGISTRY_CONNS_INIT_CAP 8u
#define BREDR_REGISTRY_DEVICES_INIT_CAP 16u
/** Pending-tally capacity (static: no allocation under noise). */
#define BREDR_REGISTRY_PENDING_CAP 128u

/** Where hop-sequence windows (full clock / AFH map, bredr_hop.h) are
 * solved. */
typedef enum {
    BREDR_HOP_SOLVER_THREAD = 0, /**< background thread (default) */
    BREDR_HOP_SOLVER_INLINE,     /**< inside submit (deterministic; tests) */
    BREDR_HOP_SOLVER_OFF,
} bredr_hop_solver_t;

typedef struct {
    uint32_t idle_reset_clkn;       /**< LAP silence (CLKN ticks) before recovery resets (default 16384, 0 = never). */
    unsigned int promote_threshold; /**< first-sight frames before a LAP earns a connection (default 1). */
    bredr_hop_solver_t hop_solver;
} bredr_registry_config_t;

/** A Bluetooth adapter on this machine: piconets it leads have a known
 *  BD_ADDR, so the registry seeds their UAP and labels the central. */
typedef struct {
    uint32_t lap;
    uint8_t uap;
    uint16_t nap;
    int dev_id;                  /**< N of hciN */
    char name[DEVICE_NAME_MAX];  /**< adapter local name ("" = unknown) */
} bredr_local_adapter_t;

#define BREDR_REGISTRY_MAX_LOCAL 8u

/** UAPs confirmed by a successful page (name / connection) per LAP. */
#define BREDR_REGISTRY_MAX_CONFIRMED 256u

typedef struct {
    uint32_t lap;
    uint8_t uap;
} bredr_confirmed_uap_t;

/** Full addresses learned from FHS packets (ring; newest wins). */
#define BREDR_REGISTRY_FHS_ADDRS 64u

typedef struct {
    uint32_t lap;
    uint8_t uap;
    uint16_t nap;
    uint32_t cod;
} bredr_fhs_addr_t;

/** Devices found by HCI inquiry (by full BD_ADDR). */
#define BREDR_REGISTRY_MAX_DISCOVERED 256u

/** One inquiry response, as handed to bredr_registry_note_discovered(). */
typedef struct {
    uint32_t lap;
    uint8_t uap;
    uint16_t nap;
    uint32_t cod;
    int8_t rssi;
    int rssi_valid;
    int8_t tx_power;
    int tx_power_valid;
    char name[DEVICE_NAME_MAX]; /**< EIR name ("" = none) */
    int name_complete;          /**< not a shortened name */
} bredr_discovered_t;

typedef struct {
    bredr_discovered_t d;
    uint64_t id;
    uint64_t first_seen_ms, last_seen_ms; /**< wall clock */
    unsigned long responses;
    bredr_remote_info_t remote;  /**< active info (for d.uap) */
    int has_remote;
} bredr_discovered_entry_t;

/** Solve windows waiting for the hop thread (one per link at most). */
#define BREDR_REGISTRY_HOP_QUEUE 64u

typedef struct {
    bredr_link_t *link;
    uint64_t connection_id;
    uint64_t device_id_central;       /**< 0 = no row yet */
    uint64_t device_id_peripheral[BREDR_LT_ADDR_COUNT]; /**< by LT_ADDR; 0 = no row yet */
    uint32_t last_clkn;
    int has_last_clkn;
    /** Active info for the central, collected for UAP remote_uap
     *  (shown only while the link's UAP matches). */
    bredr_remote_info_t remote;
    uint8_t remote_uap;
    int has_remote;
    int local_idx; /**< index into local[] when a local adapter leads it, else -1 */
    /** Ground-truth UAP (a local adapter's, or one a successful page
     *  confirmed), enforced on every packet; -1 when none. */
    int known_uap;
    /** Its central answered an HCI inquiry: the Central row exists even
     *  before central packets are heard. */
    int discovered;
} bredr_connection_t;

/** Member row; presentation fields are resolved from the owning link at
 * poll time. */
typedef struct {
    uint64_t device_id;
    uint64_t connection_id;
    uint8_t lt_addr; /**< BREDR_DEVICE_LT_CENTRAL or 0..7 */
} bredr_device_entry_t;

typedef struct bredr_registry {
    bredr_connection_t *conns;
    size_t conns_count, conns_cap;
    bredr_device_entry_t *devices;
    size_t devices_count, devices_cap;
    registry_pending_t pending; /**< first-sight LAP tally */
    uint64_t next_id;       /**< monotonic id allocator (starts at 1) */
    uint64_t epoch_base_ms; /**< wall clock at the first packet */
    uint32_t clk_base_1600; /**< rx_clk_1600 at the first packet */
    int has_epoch_base;
    uint32_t latest_rx_clk; /**< newest rx_clk_1600 submitted: "now" for rates */
    bredr_registry_config_t cfg;
    pthread_mutex_t lock;

    /* Hop solver (see bredr_hop_solver_t); guarded by lock. */
    bredr_hop_job_t *hop_queue; /**< ring of BREDR_REGISTRY_HOP_QUEUE */
    size_t hop_head, hop_count;
    uint32_t *hop_scratch;      /**< inline mode */
    pthread_t hop_thread;
    pthread_cond_t hop_cond;
    int hop_thread_started;
    int hop_stop;
    /** RF channels the receiver covers (AFH map: the rest stay unknown);
     *  all of them until bredr_registry_set_visible_channels(). */
    uint8_t visible[BREDR_HOP_CHANNELS];
    bredr_local_adapter_t local[BREDR_REGISTRY_MAX_LOCAL];
    size_t local_count;
    bredr_confirmed_uap_t confirmed[BREDR_REGISTRY_MAX_CONFIRMED];
    size_t confirmed_count;
    bredr_fhs_addr_t fhs_addrs[BREDR_REGISTRY_FHS_ADDRS];
    size_t fhs_count, fhs_next;
    bredr_discovered_entry_t *discovered; /**< BREDR_REGISTRY_MAX_DISCOVERED */
    size_t discovered_count;
    unsigned long hop_jobs;     /**< windows solved */
    double hop_solve_ms;        /**< CPU time spent solving them */
} bredr_registry_t;

/** @p cfg NULL selects the defaults. */
void bredr_registry_init(bredr_registry_t *r, const bredr_registry_config_t *cfg);
void bredr_registry_free(bredr_registry_t *r);

/**
 * Ingest one event: route it to its LAP's connection (pending-gated), apply
 * the idle reset, feed the link, and materialize member rows.
 *
 * @param touched_out   Optional: filled (under the lock) with the snapshot of
 *                      the packet's connection; zeroed (id 0) while the LAP
 *                      is still pending.
 * @param is_newest_out Optional: whether the packet is the newest in its
 *                      link's queue.
 * @return 0 on success, -1 on error.
 */
int bredr_registry_submit(bredr_registry_t *r, const bredr_event_t *event,
                          bredr_connection_snapshot_t *touched_out,
                          int *is_newest_out);

/** Change where hop windows are solved (e.g. BREDR_HOP_SOLVER_OFF to
 *  disable full-clock solving); call before submitting packets. */
void bredr_registry_set_hop_solver(bredr_registry_t *r, bredr_hop_solver_t solver);

/** Mark the RF channels the receiver decodes (@p channels, @p n entries);
 *  AFH maps report every other channel as unknown. */
void bredr_registry_set_visible_channels(bredr_registry_t *r,
                                         const uint16_t *channels, size_t n);

/** Windows solved so far and the time spent (ms). */
void bredr_registry_hop_stats(const bredr_registry_t *r, unsigned long *jobs,
                              double *ms);

/** Register this machine's adapters (replaces the list). A connection on
 *  one of their LAPs gets its UAP seeded (CLK1-6 recovery then only has to
 *  find the clock) and its central labelled "<name> (hciN)". */
void bredr_registry_set_local_adapters(bredr_registry_t *r,
                                       const bredr_local_adapter_t *list, size_t n);

/** Whether the full BD_ADDR (NAP) of (@p lap, @p uap)'s central is known:
 *  a local adapter's, an inquiry response's, or one carried by a decoded
 *  FHS. */
int bredr_registry_nap_known(bredr_registry_t *r, uint32_t lap, uint8_t uap);

/** Make @p uap ground truth for @p lap (see bredr_registry_set_remote_info). */
void bredr_registry_confirm_uap(bredr_registry_t *r, uint32_t lap, uint8_t uap);

/**
 * Record an HCI inquiry response (upsert by BD_ADDR). Its address is ground
 * truth: the UAP is confirmed for its LAP (as a successful page would), and
 * a tracked piconet on that LAP gets its Central row (materialized if need
 * be) flagged discoverable, with the NAP, name and Class of Device filled
 * in where nothing better is known. Returns 1 for a device not seen before,
 * 0 for an update, -1 when the table is full.
 */
int bredr_registry_note_discovered(bredr_registry_t *r, const bredr_discovered_t *d);

/** Fill out[] with the discovered devices whose LAP matches no tracked
 *  piconet (those show as their piconet's Central instead); returns the
 *  count. */
size_t bredr_registry_get_discovered(const bredr_registry_t *r,
                                     bredr_discovered_snapshot_t *out, size_t max);

/**
 * Store active info for (@p lap, @p uap)'s central (replaces any earlier
 * info). Info with anything collected (@p info->have) came from a page that
 * only succeeds at the right UAP: @p uap becomes ground truth for @p lap
 * and is enforced from then on, across tracking loss and recovery (the
 * link is re-seeded with it). Info with nothing collected is refused once
 * the link's UAP is no longer @p uap. A device found by inquiry at
 * (@p lap, @p uap) keeps a copy too. Returns 0, or -1 when refused / neither
 * a connection nor a discovered device has that address.
 */
int bredr_registry_set_remote_info(bredr_registry_t *r, uint32_t lap, uint8_t uap,
                                   const bredr_remote_info_t *info);

/** Fill out[] with at most @p max connection snapshots; returns the count. */
size_t bredr_registry_get_connections(const bredr_registry_t *r,
                                      bredr_connection_snapshot_t *out,
                                      size_t max);

/** Fill out[] with at most @p max member-device snapshots; returns the count. */
size_t bredr_registry_get_devices(const bredr_registry_t *r,
                                  bredr_device_snapshot_t *out,
                                  size_t max);

#ifdef __cplusplus
}
#endif

#endif /* BREDR_REGISTRY_H */

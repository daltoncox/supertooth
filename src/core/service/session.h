#ifndef SESSION_H
#define SESSION_H

#include <pthread.h>
#include <stddef.h>
#include <stdint.h>
#include <stdatomic.h>

#include "ble_channel_processor.h"
#include "bredr_channel_processor.h"
#include "channelizer_service.h"
#include "ble_registry.h"
#include "bredr_registry.h"
#include "receive_event_models.h"
#include "sample_dispatcher.h"
#include "radio_common.h"
#include "collector.h"
#include "bredr_active_info.h"
#include "hci_backend.h"

#ifdef __cplusplus
extern "C" {
#endif

/** Protocol whose channel window defines the radio tuning.
 *  SESSION_REF_BLE is for BLE-only sessions. Hybrid sessions always use
 *  SESSION_REF_BREDR on a single shared 1 MHz channelizer (session_tune()
 *  rejects BLE-ref tunes once both protocols are enabled). */
typedef enum {
    SESSION_REF_BLE   = 0,  /**< Window is an LE RF channel range (BLE-only). */
    SESSION_REF_BREDR = 1,  /**< Window is a BR/EDR channel range; BLE fans out inside it. */
} session_protocol_ref_t;

typedef void (*session_ble_packet_fn)(const ble_event_t *event, void *user);
typedef void (*session_bredr_packet_fn)(const bredr_event_t *event,
                                         const bredr_connection_snapshot_t *connection,
                                         void *user);
/** Active info for (LAP, UAP)'s central changed (worker thread). */
typedef void (*session_bredr_remote_info_fn)(uint32_t lap, uint8_t uap,
                                             const bredr_remote_info_t *info,
                                             void *user);
/** A discoverable device found by inquiry for the first time. */
typedef void (*session_bredr_discovered_fn)(const bredr_discovered_t *d, void *user);
/** The radio is open, configured and streaming (session_run()'s thread). */
typedef void (*session_started_fn)(void *user);

typedef struct {
    radio_device_type_t device_type;
    const char *device_id;
    int debug;

    /* Unified gain selection (parsed from -g/--gain; see radio_common.h).
     * Zero-initialized (present == 0) means "device defaults":
     * see radio_gain_default(). */
    radio_gain_spec_t gain;

    /* File replay only: 1 = exhaustive (backpressure, never drop for pacing
     * reasons), 0 = realtime wall-clock pacing (default). Ignored for live
     * radios. */
    int file_exhaustive;

    /* PFB slice workers for the shared channelizer (see
     * service/channelizer_service.h). Zero-initialized (0) picks a count from
     * the sample rate and core count; nonzero forces that many (clamped to
     * CHANNELIZER_SERVICE_MAX_WORKERS). */
    unsigned int pfb_workers;
} session_config_t;

typedef struct {
    unsigned int enforce_crc;  /* 1 = drop frames whose BLE CRC fails (default on) */
    /* LE PHYs to demodulate (LE_PHY_MASK_*); 0 = LE_PHY_MASK_ALL. LE 2M
     * reads 4 Msps BLE bins (BLE-only 2 MHz grid) or, on the hybrid 1 MHz
     * grid, three adjacent bins rebuilt into one 4 Msps stream. */
    unsigned int phys;
} session_ble_config_t;

/** BR/EDR settings: access-code error tolerance and the optional LAP
 *  filter (see bredr_channel_processor.h). */
typedef bredr_channel_config_t session_bredr_config_t;

/** Per-stage breakdown of where blocks were dropped during a session. Read this
 *  (not the live dispatcher counters) after a run: session_run() resets the
 *  live counters on teardown, and the snapshot is taken just before that.
 *  The single shared channelizer service has three stages:
 *    - rf   : radio dispatcher (radio -> channelizer feeder).
 *    - work : the slice queue between the feeder and the PFB workers.
 *    - out  : the output dispatcher (PFB workers -> channel workers).
 *  Sub-reasons:
 *    - rf_pool_exhausted / out_pool_exhausted : a producer could not allocate
 *      a block from the pool (the radio for rf, the PFB workers for out).
 *    - rf_consumer_full / out_consumer_full : a reader's queue was full, i.e.
 *      a consumer was not keeping up (the channelizer feeder for rf, a
 *      channel worker for out).
 *    - work_dropped : the feeder had no free slice slot, i.e. every PFB
 *      worker was busy and the queue behind them was full (add workers or
 *      cores). Counted per slice (one RF block yields one slice).
 *  worker_count is the number of PFB workers at snapshot time (0 when the
 *  service never ran). radio_gaps counts discontinuities inside the radio
 *  itself (BirriaSDR capture-ring overruns: samples lost before USB, of
 *  the library gives no length; the sample clock is advanced by the
 *  firmware's fixed overrun loss, or wall time for full restarts),
 *  read once the radio has stopped; 0 for radios that cannot report them. */
typedef struct {
    unsigned long rf_pool_exhausted;
    unsigned long rf_consumer_full;
    unsigned long work_dropped;
    unsigned long out_pool_exhausted;
    unsigned long out_consumer_full;
    unsigned int worker_count;
    unsigned long radio_gaps;
} session_drop_breakdown_t;

typedef struct session {
    uint32_t lo_frequency_hz;
    uint32_t sample_rate_hz;

    int ble_enabled;
    unsigned int ble_phys;     /**< requested LE_PHY_MASK_* */
    int bredr_enabled;

    session_ble_packet_fn  ble_cb;
    void *ble_user;

    session_bredr_config_t  bredr_cfg;
    session_bredr_packet_fn bredr_cb;
    void *bredr_user;

    sample_dispatcher_t *dispatcher;

    /**
     * Channelization service (one time-sliced PFB, owned output dispatcher,
     * feeder/worker/committer threads). Single instance for every mode:
     * 1 MHz grid for BR/EDR and hybrid sessions (BLE fans out over the same
     * bins), 2 MHz grid for
     * BLE-only sessions (power saver, transparent 1 MHz fallback).
     */
    channelizer_service_t *chan_svc;
    int                   chan_svc_running;

    ble_registry_t      ble_registry;  /**< owns BLE devices + connections. */
    bredr_registry_t    bredr_registry;

    /** Per-protocol collector: channel processors submit decoded events here; a
     *  dedicated thread drains the queue, runs the tracker, and invokes the
     *  presentation callback. Keeps BLE and BR/EDR from contending on a shared
     *  tracker mutex and decouples block lifetime from presentation cost. */
    collector_t         ble_collector;
    collector_t         bredr_collector;

    ble_channel_processor_t   *ble_channels;
    size_t                     ble_channel_count;
    bredr_channel_processor_t *bredr_channels;
    size_t                     bredr_channel_count;

    pthread_t *worker_threads;
    size_t     worker_count;

    /** Channel processors are run by a small pool of group threads (one per
     *  online CPU, at most one per channel) instead of one thread each:
     *  every reader sees the same block sequence, so a group thread walks
     *  its channels in turn and rarely sleeps, instead of ~119 threads all
     *  being woken per output block. */
    struct session_chan_group *chan_groups;
    int        workers_running;

    /* Written by session_request_stop() (often from another thread) and read by
     * the run loop / worker threads; atomic + acquire/release so the stop is
     * observed promptly on all architectures (incl. ARM64 where plain volatile
     * does not guarantee cross-thread visibility). */
    _Atomic unsigned int shutdown_requested;

    session_config_t config;

    radio_device_t *device;

    /* Set once teardown has run so session_destroy() is idempotent (it may be
     * called both from within session_run() and by the owner afterwards). */
    int torn_down;

    /* session_set_teardown_cb(): called once in teardown, registries intact. */
    void (*teardown_cb)(const struct session *session, void *user);
    void *teardown_user;

    /* Snapshot of the total dropped-block count, taken just before the
     * dispatchers are reset during session_destroy().  The live counters are
     * zeroed by the reset, so this is what callers must read after a run. */
    unsigned long dropped_blocks_total;

    /* Per-stage breakdown of dropped blocks (see session_drop_breakdown_t).
     * Snapshotted at the same point as dropped_blocks_total. */
    session_drop_breakdown_t dropped_breakdown;

    /* Collector overwrite-oldest drops, snapshotted in session_destroy()
     * before the queues are torn down (same pattern as the block counters
     * above). Always 0 in exhaustive mode short of a shutdown race. */
    unsigned long ble_collector_dropped;
    unsigned long bredr_collector_dropped;

    /* BLE frame counts: emitted = every event reaching
     * session_process_ble_event (i.e. every VALID_PACKET the BLE processors
     * forwarded); confirmed = subset the registry surfaced
     * (ble_registry_submit returned 1: accepted advertising frame or
     * CRC-gated data frame). Sole writer is the single BLE collector thread. */
    unsigned long ble_frames_emitted;
    unsigned long ble_frames_confirmed;

    /* BR/EDR frame count: emitted = every event reaching
     * session_process_bredr_event (i.e. every valid packet the BR/EDR
     * processors forwarded). No confirmation stage exists for BR/EDR, so
     * emitted is the only metric. Sole writer is the single BR/EDR
     * collector thread. */
    unsigned long bredr_frames_emitted;

    /* Hop-solver totals, snapshotted in session_destroy() before the
     * registry is freed (same pattern as the counters above). */
    unsigned long bredr_hop_jobs;
    double bredr_hop_ms;
    ble_registry_stats_t ble_discovery_stats;

    /* Active Info Collection (session_enable_bredr_active_info()). */
    hci_backend_t       *hci_backend;
    bredr_active_info_t *active_info;
    session_bredr_remote_info_fn remote_info_cb;
    void                *remote_info_user;
    session_bredr_discovered_fn discovered_cb;
    void                *discovered_user;
    session_started_fn   started_cb;
    void                *started_user;
    /* This machine's adapters (session_enable_bredr()): their piconets are
     * labelled and UAP-seeded by the registry, and never probed. */
    uint32_t             local_laps[BREDR_REGISTRY_MAX_LOCAL];
    size_t               local_lap_count;
    unsigned int         discover_interval_s; /**< 0 = default */
    /** Discovery without SESSION_PROBE_DISCOVERABLE_PAGE: found devices
     *  are never paged until their piconet is tracked. */
    int                  protect_discoverable;
} session_t;

int  session_init(session_t *session, const session_config_t *cfg);
void session_enable_ble(session_t *session,
                         const session_ble_config_t *cfg,
                         session_ble_packet_fn cb, void *user);
/** Full-clock solving for BR/EDR piconets (hop-sequence CLK27 + AFH map,
 *  and UAP tie-breaks from hop evidence). On by default after
 *  session_init(); call before session_run(). */
void session_set_bredr_full_clock_solving(session_t *session, bool on);

/* session_enable_bredr_active_info() probes (bitmask). */
#define SESSION_PROBE_NAMES    0x1u /**< Remote Name Request (no privileges) */
#define SESSION_PROBE_EXTENDED 0x2u /**< LMP version, manufacturer, features
                                         (ACL link: needs CAP_NET_RAW) */
#define SESSION_PROBE_DISCOVERABLE 0x4u /**< periodic HCI inquiry for
                                             discoverable devices (no
                                             privileges) */
#define SESSION_PROBE_DISCOVERABLE_PAGE 0x8u /**< with DISCOVERABLE: found
                                             devices get the enabled probes
                                             too (name request, connection),
                                             which page them. Off = never
                                             paged: what they are comes from
                                             inquiry responses (EIR) only,
                                             until the SDR hears their
                                             piconet */

/** Inquiry intervals offered (seconds, end of one inquiry to the start of
 *  the next; each inquiry lasts 10.24 s). */
#define SESSION_DISCOVER_INTERVALS {10u, 30u, 60u, 120u, 300u}
#define SESSION_DISCOVER_INTERVAL_DEFAULT_S 30u

/** Whether @p seconds is one of SESSION_DISCOVER_INTERVALS. */
bool session_discover_interval_valid(unsigned int seconds);

/** Inquiry interval for SESSION_PROBE_DISCOVERABLE (one of
 *  SESSION_DISCOVER_INTERVALS; others select the default). Call before
 *  session_enable_bredr_active_info(). */
void session_set_bredr_discover_interval(session_t *session, unsigned int seconds);

/**
 * Active Info Collection: once a piconet central's LAP+UAP is recovered,
 * query it over local adapter hci@p hci_dev and attach the result to its
 * connection snapshot (see bredr_active_info.h). @p probes picks what is
 * collected (SESSION_PROBE_*). With SESSION_PROBE_DISCOVERABLE the adapter
 * also runs inquiries while no query is due; found devices are listed
 * (session_get_bredr_discovered()) with what their inquiry responses carry
 * (name, Class of Device, RSSI from EIR); they are paged by the probes only
 * with SESSION_PROBE_DISCOVERABLE_PAGE (a found device whose piconet the
 * SDR hears is a central like any other).
 * Opens the
 * adapter now; only SESSION_PROBE_EXTENDED may show a polkit prompt (see
 * hci_backend.h). When extended info cannot get privileges, names and
 * discovery (if requested) go on.
 * @p msg (optional) receives a one-line status: the access mode in use, or
 * why a probe is unavailable. Returns 0 when everything requested is
 * enabled, 1 when only part of it is (e.g. names without extended info), -1
 * when nothing is (the session runs on without it). Call before
 * session_run().
 */
int session_enable_bredr_active_info(session_t *session, int hci_dev,
                                     unsigned int probes, char *msg,
                                     size_t msg_len);

/**
 * Be called once during teardown (session_destroy(), which session_run()
 * runs itself before returning), after capture has stopped and while the
 * registries still hold everything: the last moment session_get_*() can
 * read the device list. Runs on the tearing-down thread. Call after
 * session_init().
 */
typedef void (*session_teardown_fn)(const session_t *session, void *user);
void session_set_teardown_cb(session_t *session, session_teardown_fn cb, void *user);

/** Be told when a central's active info changes (called on the probe
 *  worker thread, after the registry has it). Call before session_run(). */
void session_set_bredr_remote_info_cb(session_t *session,
                                      session_bredr_remote_info_fn cb, void *user);

/** Be told when SESSION_PROBE_DISCOVERABLE finds a device for the first
 *  time (probe worker thread, after the registry has it). Call before
 *  session_run(). */
void session_set_bredr_discovered_cb(session_t *session,
                                     session_bredr_discovered_fn cb, void *user);

/** Be told once the radio is streaming: session_run() calls @p cb on its own
 *  thread after the radio opened, configured and started (a takeover or a
 *  slow device open can take seconds), not when the run fails before that.
 *  Call after session_init(), before session_run(). */
void session_set_started_cb(session_t *session, session_started_fn cb,
                            void *user);

void session_enable_bredr(session_t *session,
                           const session_bredr_config_t *cfg,
                           session_bredr_packet_fn cb, void *user);
int  session_tune(session_t *session,
                  session_protocol_ref_t ref,
                  unsigned int bottom_channel,
                  unsigned int channel_count);

/* Pre-init layout check: is (device, enables, ref, bottom, count) tuneable?
 * Pure function of its arguments — needs no session object. Apps call this
 * (instead of reaching into the channelizer/radio layers) to validate CLI /
 * UI values early with specific diagnostics. session_tune() enforces the
 * identical checks, so validation can never drift from tuning. */
typedef enum {
    SESSION_LAYOUT_OK = 0,
    SESSION_LAYOUT_BAD_RANGE,     /* count 0, band overflow, bad ref */
    SESSION_LAYOUT_RATE_EXCEEDED, /* device cannot sustain the sample rate */
    SESSION_LAYOUT_NO_LANE_SPLIT, /* no even <=20 MHz lane split */
    SESSION_LAYOUT_RATE_UNSUPPORTED, /* device has no such rate (BirriaSDR: 10/20/40/80 Msps) */
} session_layout_status_t;

session_layout_status_t session_validate_layout(
    radio_device_type_t device_type,
    int ble_enabled, int bredr_enabled,
    session_protocol_ref_t ref,
    unsigned int bottom_channel,
    unsigned int channel_count);

/**
 * LO and sample rate that session_tune() applies for a window (band and
 * range checked; no device check). Lets apps show the tune without
 * duplicating the layout math.
 */
session_layout_status_t session_compute_tune(session_protocol_ref_t ref,
                                             unsigned int bottom_channel,
                                             unsigned int channel_count,
                                             uint32_t *lo_hz,
                                             uint32_t *rate_hz);

/**
 * Valid window channel counts for @p device_type on @p ref's grid,
 * ascending: the counts session_validate_layout() accepts (BR/EDR grid:
 * even counts plus 79 "all"; LE grid: 1..40). Returns the number written.
 */
size_t session_supported_counts(radio_device_type_t device_type,
                                session_protocol_ref_t ref,
                                unsigned int *out, size_t max);

/* Thin wrappers so apps never touch the lane planner or radio ceilings
 * directly: snap a BR/EDR count down to the nearest supported lane split,
 * the default BR/EDR or BLE count for a device, and a device's max sample
 * rate (for user-facing diagnostics). */
unsigned int session_snap_bredr_count(unsigned int count);

/**
 * Whether Bluetooth adapter hci@p hci_dev belongs to the receiver itself
 * (a BirriaSDR dongle is also an MT7921 Bluetooth controller, and a session
 * takes both functions away). Apps refuse to probe over such an adapter.
 * Check before the session starts: the adapter disappears at takeover.
 */
bool session_device_owns_hci(radio_device_type_t device_type,
                             const char *device_id, int hci_dev);
/* The default window is the widest the device sustains. */
unsigned int session_default_bredr_count(radio_device_type_t device_type);
unsigned int session_default_ble_count(radio_device_type_t device_type);
uint32_t session_device_max_rate_hz(radio_device_type_t device_type);
/* Printable device-type name for diagnostics (e.g. "hackrf"). */
const char *session_device_type_name(radio_device_type_t device_type);
/**
 * Find the default live radio device (first identifier of the first live
 * device type; file replay is not enumerable hardware and is skipped).
 * Covers any live type so future radios are picked up automatically.
 * @param out_type    Optional output for the device type.
 * @param out_id      Optional buffer receiving the NUL-terminated id.
 * @param out_id_len  Size of @p out_id in bytes (ignored when @p out_id NULL).
 * @return RADIO_SUCCESS on success, RADIO_DEVICE_NOT_FOUND when no live
 *         device is present, -1 on bad arguments.
 * Both outputs are optional: passing NULL/NULL/0 probes for existence.
 */
int session_get_default_device(radio_device_type_t *out_type,
                               char *out_id, size_t out_id_len);
/* Run until session_request_stop() or the end of a file replay. Returns 0
 * then; a RADIO_* error when the radio fails to open/configure/start, or
 * RADIO_ERROR when a live radio's stream ends by itself mid-run (the reason
 * is in radio_last_error()). */
int  session_run(session_t *session);
void session_request_stop(session_t *session);
int  session_destroy(session_t *session);


/** Snapshot polling API for the device/connection list (caller-provided
 *  array, core fills up to @p max entries and returns the number written). */
size_t session_get_bredr_devices(const session_t *session,
                                 bredr_device_snapshot_t *out, size_t max);
size_t session_get_bredr_connections(const session_t *session,
                                     bredr_connection_snapshot_t *out, size_t max);
/** Discoverable devices (HCI inquiry) in no tracked piconet. */
size_t session_get_bredr_discovered(const session_t *session,
                                    bredr_discovered_snapshot_t *out, size_t max);
size_t session_get_ble_devices(const session_t *session,
                               ble_device_snapshot_t *out, size_t max);
size_t session_get_ble_connections(const session_t *session,
                                   ble_connection_snapshot_t *out, size_t max);

unsigned long session_dropped_blocks(const session_t *session);
void session_dropped_blocks_breakdown(const session_t *session,
                                       session_drop_breakdown_t *out);

void session_ble_frame_counts(const session_t *session,
                              unsigned long *emitted,
                              unsigned long *confirmed);

unsigned long session_bredr_frame_count(const session_t *session);

/** BLE connection-discovery counters (first-sight table, promotions,
 *  confirmations, confirm latency); after teardown, the snapshot from
 *  session_destroy(). */
/** LE PHYs the session demodulates: the requested mask, minus LE 2M when
 *  the channels could not run it (a grid with fewer than 3 bins). Valid
 *  once BLE is enabled; before the channels are built it reports the
 *  request. */
unsigned int session_ble_phys(const session_t *session);

void session_ble_discovery_stats(const session_t *session,
                                 ble_registry_stats_t *out);

/** Hop-sequence windows solved (full clock / AFH map) and the solver time
 *  in ms; after teardown, the snapshot from session_destroy(). */
void session_bredr_hop_stats(const session_t *session, unsigned long *jobs,
                             double *ms);

/* Collector overwrite-oldest drops per protocol (see
 * session_t.ble/bredr_collector_dropped). After teardown these read the
 * snapshot taken in session_destroy(); pass NULL for either side. */
void session_collector_dropped(const session_t *session,
                               unsigned long *ble,
                               unsigned long *bredr);

/* Test-only helper: build the BLE/BR/EDR channel processors for the current
 * tune + enable state (without opening the radio) and report the counts.
 * Returns 0 on success; *ble_count / *bredr_count receive the processor
 * counts. Used by tests/service/test_channel_layout.c. */
int session_create_channels_for_test(session_t *session,
                                     size_t *ble_count,
                                     size_t *bredr_count);

#ifdef __cplusplus
}
#endif

#endif /* SESSION_H */

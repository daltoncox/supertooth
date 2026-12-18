/**
 * @file bredr_active_info.h
 * @brief Active Info Collection: once a piconet's central LAP+UAP is known,
 *        query it over a local HCI adapter (name, LMP version, manufacturer,
 *        feature pages) and hand the results to a sink (the registry).
 *
 * Paging needs only LAP+UAP, so the NAP is sent as 0x0000. One worker
 * thread runs the queries one at a time (an adapter pages one target at a
 * time). Steps that fail (ACL setup to phones often does the first time)
 * are retried with backoff while the piconet is still being heard:
 * 5 s, 15 s, 30 s, 60 s, then every 120 s, up to max_attempts.
 *
 * Discovery (optional): while no query is due, the worker runs an inquiry
 * every discover_interval_ms to find discoverable devices. An inquiry gives
 * way to queries: it is cancelled as soon as a query for a target that was
 * not found by that same inquiry becomes due. Each response is published to
 * discover_sink and, when the sink accepts it, the device is queued for the
 * same queries as a piconet central the SDR heard.
 *
 * The query is a function pointer so tests run without hardware; in
 * inline mode work runs synchronously inside observe()/poll().
 */
#ifndef BREDR_ACTIVE_INFO_H
#define BREDR_ACTIVE_INFO_H

#include <stdint.h>

#include "device_models.h"
#include "hci_info_query.h"
#include "hci_inquiry.h"

#ifdef __cplusplus
extern "C" {
#endif

/** Run the steps @p want against LAP/UAP, merging into @p info; returns the
 *  steps completed. */
typedef uint32_t (*bredr_active_query_fn)(void *ctx, uint32_t lap, uint8_t uap,
                                          uint32_t want, hci_remote_info_t *info);
/** Interrupt a query in flight (called from another thread on stop). */
typedef void (*bredr_active_cancel_fn)(void *ctx);
/** Publish the current state for LAP/UAP (never called with locks held). */
typedef void (*bredr_active_sink_fn)(void *ctx, uint32_t lap, uint8_t uap,
                                     const bredr_remote_info_t *info);
/** Monotonic ms (tests inject a fake clock). */
typedef double (*bredr_active_clock_fn)(void *ctx);
typedef void (*bredr_active_log_fn)(void *ctx, const char *line);
/** Whether (LAP, UAP)'s central NAP is already known (from an FHS or a
 *  local adapter). Called on the worker thread, without the service lock. */
typedef int (*bredr_active_nap_known_fn)(void *ctx, uint32_t lap, uint8_t uap);

/** Per inquiry response (worker thread, no locks held). */
typedef void (*bredr_active_discover_result_fn)(void *ctx, const hci_inquiry_result_t *r);
/** Run one inquiry of @p length x 1.28 s with the query backend (query_ctx),
 *  reporting responses to @p on_result and stopping early when @p preempt
 *  returns nonzero (*@p preempted = 1). Returns an HCI status (0 = ran). */
typedef uint8_t (*bredr_active_discover_fn)(void *ctx, uint8_t length,
                                            int (*preempt)(void *), void *preempt_ctx,
                                            bredr_active_discover_result_fn on_result,
                                            void *result_ctx, int *preempted);
/** Publish an inquiry response; return nonzero to queue the device for
 *  queries (0 e.g. for this machine's own adapters). */
typedef int (*bredr_active_discover_sink_fn)(void *ctx, const hci_inquiry_result_t *r);

typedef struct {
    bredr_active_query_fn query;
    bredr_active_cancel_fn cancel;  /**< optional */
    /** Optional: called on the worker thread about once a second between
     *  queries (never concurrently with query), e.g. adapter keepalive. */
    bredr_active_cancel_fn idle;
    void *query_ctx;
    uint32_t allowed_steps;         /**< HCI_INFO_* the backend can do */

    bredr_active_sink_fn sink;      /**< optional */
    void *sink_ctx;

    int inline_mode;                /**< no thread: run due work in observe/poll */
    bredr_active_clock_fn clock;    /**< optional (NULL = CLOCK_MONOTONIC) */
    void *clock_ctx;
    bredr_active_log_fn log;        /**< optional progress lines */
    void *log_ctx;

    unsigned int max_attempts;      /**< 0 = default (8) */
    /** NAP discovery: while this says the NAP is unknown (and the backend
     *  allows HCI_INFO_ROLE_SWITCH), queries also run role-switch cycles so
     *  the central sends an FHS for the SDR. NULL disables it. */
    bredr_active_nap_known_fn nap_known;
    void *nap_known_ctx;
    unsigned int max_role_switch_attempts; /**< 0 = default (4) */
    double stale_ms;                /**< pause retries when unheard this long (0 = 300 s) */

    /* Discovery (all optional; off unless discover and discover_interval_ms). */
    bredr_active_discover_fn discover;      /**< runs with query_ctx */
    bredr_active_discover_sink_fn discover_sink;
    void *discover_sink_ctx;
    double discover_interval_ms;    /**< end of one inquiry to start of the next */
    uint8_t discover_length;        /**< x 1.28 s (0 = HCI_INQUIRY_DEFAULT_LENGTH) */
    /** Steps never run on a device only inquiry found (e.g. every step
     *  that pages it: HCI_INFO_ALL | HCI_INFO_ROLE_SWITCH, so nothing is
     *  learnt from it but its inquiry responses). Lifted once the SDR hears
     *  its piconet (observe with a valid UAP). */
    uint32_t discovered_exclude_steps;
} bredr_active_info_config_t;

typedef struct bredr_active_info bredr_active_info_t;

bredr_active_info_t *bredr_active_info_create(const bredr_active_info_config_t *cfg);

/** Stop the worker (interrupting a query in flight) and free. */
void bredr_active_info_free(bredr_active_info_t *s);

/**
 * Note a packet on @p lap. The first time (LAP, UAP) is seen with
 * @p uap_valid it is queued; inquiry LAPs (GIAC/LIAC) are ignored. A new
 * UAP on the same LAP supersedes the old target. Cheap; call per packet.
 */
void bredr_active_info_observe(bredr_active_info_t *s, uint32_t lap, uint8_t uap,
                               int uap_valid);

/** Inline mode: run every query (and the inquiry, when idle) due now. */
void bredr_active_info_poll(bredr_active_info_t *s);

/** Retry delay (ms) after @p attempts queries. */
double bredr_active_info_backoff_ms(unsigned int attempts);

/** Copy @p src into a presentation struct (UTF-8-safe name truncation). */
void bredr_active_info_to_remote(const hci_remote_info_t *src, int state,
                                 unsigned int attempts, bredr_remote_info_t *dst);

#ifdef __cplusplus
}
#endif

#endif /* BREDR_ACTIVE_INFO_H */

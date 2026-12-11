/**
 * @file hci_backend.h
 * @brief Privilege-aware access to an HCI adapter for active queries.
 *
 * Remote Name Request is on the kernel's unprivileged HCI whitelist, but
 * Create Connection (needed for version / features) requires CAP_NET_RAW.
 * hci_backend_open() picks, in order:
 *
 *   1. IN_PROCESS : this process already has CAP_NET_RAW (root or file
 *                   capabilities) -> raw socket here.
 *   2. HELPER     : spawn `supertooth-hci-helper hciN` (a tiny binary that
 *                   only runs these queries). Run directly when it carries
 *                   file capabilities, else through `pkexec` (polkit prompts
 *                   graphically, or on the terminal).
 *   3. NAME_ONLY  : unprivileged raw socket; names only.
 *
 * Opening may block while polkit asks for a password.
 */
#ifndef HCI_BACKEND_H
#define HCI_BACKEND_H

#include <stddef.h>
#include <stdint.h>

#include "hci_info_query.h"
#include "hci_inquiry.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    HCI_BACKEND_NONE = 0,
    HCI_BACKEND_IN_PROCESS,
    HCI_BACKEND_HELPER,
    HCI_BACKEND_NAME_ONLY,
} hci_backend_kind_t;

typedef struct hci_backend hci_backend_t;

/** Helper executable name (installed next to the apps or in libexec). */
#define HCI_HELPER_NAME "supertooth-hci-helper"

/**
 * Open adapter hci@p dev_id. @p allow_elevation permits spawning the helper
 * (and a polkit prompt); pass it only when extended info (version /
 * features) is wanted, since names need no privileges. @p msg receives a
 * one-line description of the outcome (the backend chosen, or why it failed / was degraded).
 * Returns NULL when the adapter cannot be used at all.
 */
hci_backend_t *hci_backend_open(int dev_id, int allow_elevation, char *msg,
                                size_t msg_len);

hci_backend_kind_t hci_backend_kind(const hci_backend_t *b);
/** Steps this backend can perform (HCI_INFO_*). */
uint32_t hci_backend_allowed_steps(const hci_backend_t *b);
const char *hci_backend_kind_name(hci_backend_kind_t kind);

/** Run the missing steps @p want (blocking; merges into @p info). Returns
 *  the steps completed by this call. */
uint32_t hci_backend_query(hci_backend_t *b, const hci_bdaddr_t *addr,
                           uint32_t want, hci_remote_info_t *info);

/**
 * Run one inquiry (see hci_inquiry_run()) on the adapter, for any backend
 * kind: Inquiry needs no privileges, so the helper is not involved. Ends
 * early when @p cancelled says so or the backend is cancelled. Call from
 * the thread that runs queries.
 */
uint8_t hci_backend_inquiry(hci_backend_t *b, uint8_t length,
                            int (*cancelled)(void *user), void *cancel_user,
                            hci_inquiry_result_fn cb, void *cb_user, int *was_cancelled);

/**
 * Inquiry responses only carry the device's name (EIR) in extended inquiry
 * mode. The kernel sets it at power-on, but a controller that resets itself
 * (some USB dongles do) falls back to standard mode, and every name then
 * costs a page. hci_backend_inquiry() checks the mode before each inquiry
 * and restores it when it can (privileged backends). When the mode changed
 * since the last call, this copies a one-line note about it into @p buf and
 * returns 1; otherwise 0.
 */
int hci_backend_take_inquiry_note(hci_backend_t *b, char *buf, size_t len);

/** Keep the adapter answering between queries: some USB controllers stop
 *  answering after a long autosuspend and get reset by the kernel. Sends
 *  a harmless command at most once a second while USB autosuspend is on,
 *  and follows the adapter by address if its index changed. Call from the
 *  thread that runs queries (not thread-safe against hci_backend_query). */
void hci_backend_keepalive(hci_backend_t *b);

/** The adapter's current index (follows kernel resets). */
int hci_backend_dev_id(const hci_backend_t *b);

/** Ask a running query to stop soon (thread-safe; idempotent). */
void hci_backend_cancel(hci_backend_t *b);
void hci_backend_close(hci_backend_t *b);

/* ---- Helper wire protocol (fixed-size, same build on both sides) ------ */

#define HCI_HELPER_MAGIC 0x53544831u /* "STH1" */

typedef struct {
    uint32_t magic;
    int32_t status;      /**< 0 = ready, else errno-style */
    char msg[128];
} hci_helper_hello_t;

typedef struct {
    uint32_t magic;
    hci_bdaddr_t addr;
    uint8_t pad[2];
    int32_t dev_id;          /**< adapter's current index (it can change) */
    uint32_t want;
    hci_remote_info_t info;  /**< state so far (merged into) */
} hci_helper_request_t;

/** hci_helper_request_t.want with this bit set: no query, set the inquiry
 *  mode to (want & 0xFF); hci_helper_response_t.completed = HCI status. */
#define HCI_HELPER_WANT_INQUIRY_MODE 0x80000000u

typedef struct {
    uint32_t magic;
    uint32_t completed;
    hci_remote_info_t info;
} hci_helper_response_t;

/** CAP_NET_RAW in this process's effective set (root included). */
int hci_have_net_raw(void);

#ifdef __cplusplus
}
#endif

#endif /* HCI_BACKEND_H */

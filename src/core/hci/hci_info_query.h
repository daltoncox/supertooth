/**
 * @file hci_info_query.h
 * @brief `hcitool info`-style remote identity query over a raw HCI socket:
 *        Remote Name Request, then (over an ACL link) remote version,
 *        supported features and extended feature pages.
 *
 * The query is incremental: @p want names the steps still missing, the
 * result keeps whatever succeeded, so a caller can retry only what failed
 * (ACL setup to phones often fails the first time).
 */
#ifndef HCI_INFO_QUERY_H
#define HCI_INFO_QUERY_H

#include <stdint.h>

#include "hci_raw.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Steps (bitmask). */
#define HCI_INFO_NAME         0x01u
#define HCI_INFO_FEATURES     0x02u
#define HCI_INFO_VERSION      0x04u
#define HCI_INFO_EXT_FEATURES 0x08u
/** Steps that need an ACL connection. */
#define HCI_INFO_ACL_STEPS (HCI_INFO_FEATURES | HCI_INFO_VERSION | HCI_INFO_EXT_FEATURES)
#define HCI_INFO_ALL (HCI_INFO_NAME | HCI_INFO_ACL_STEPS)
/**
 * Role-switch cycles on a link this query creates: each switch that makes
 * the remote master makes it send an FHS (its full BD_ADDR, NAP included)
 * for the SDR to catch; the controller never reports that NAP to the host.
 * Not a collected field: never set in hci_remote_info_t.done (it is
 * re-requested until the NAP is seen) and not part of HCI_INFO_ALL.
 */
#define HCI_INFO_ROLE_SWITCH  0x10u
/** Steps that need CAP_NET_RAW (an ACL connection). */
#define HCI_INFO_PRIVILEGED_STEPS (HCI_INFO_ACL_STEPS | HCI_INFO_ROLE_SWITCH)

/** Feature pages kept (0 = LMP features, 1 = host, 2 = CSB/SC). */
#define HCI_INFO_MAX_PAGES 3u

/** Byte 7 bit 7 of feature page 0: the remote has extended feature pages. */
#define HCI_LMP_EXT_FEATURES_BYTE 7u
#define HCI_LMP_EXT_FEATURES_BIT  0x80u

typedef struct {
    uint32_t done;                  /**< HCI_INFO_* steps completed */
    char name[HCI_NAME_MAX + 1u];
    uint8_t features[HCI_INFO_MAX_PAGES][8];
    uint8_t pages_valid;            /**< bit p = page p read */
    uint8_t max_page;               /**< remote's highest page (ext features) */
    uint8_t lmp_version;
    uint16_t manufacturer;          /**< Bluetooth SIG company id */
    uint16_t lmp_subversion;
    /** The remote's full BD_ADDR as the controller/kernel reported it, when
     *  that carries a NAP (we page with 0x0000; a controller that learned
     *  the real one from the remote's FHS may report it). Ground truth. */
    hci_bdaddr_t full_addr;
    uint8_t full_addr_valid;
    uint32_t role_switches;         /**< remote-became-master switches so far
                                         (cumulative; each sent an FHS) */
    uint8_t last_status;            /**< status of the last failing step (0 = none) */
    uint32_t last_failed_step;      /**< HCI_INFO_* of that step */
} hci_remote_info_t;

typedef struct {
    int name_timeout_ms;   /**< Remote Name Request (default 15000) */
    int conn_timeout_ms;   /**< Create Connection (default 20000) */
    int cmd_timeout_ms;    /**< each remote read (default 10000) */
    int role_switch_cycles; /**< HCI_INFO_ROLE_SWITCH: remote-master switches
                                 per query (default 3) */
    int role_hold_ms;      /**< pause between switches (default 200) */
    /** Optional: polled while waiting; nonzero aborts the query. */
    int (*cancelled)(void *user);
    void *user;
} hci_query_opts_t;

/** Fill @p o with the defaults. */
void hci_query_opts_default(hci_query_opts_t *o);

/**
 * Run the missing steps @p want against @p addr on an open socket.
 * ACL steps are only attempted when @p allow_acl (Create Connection needs
 * CAP_NET_RAW); an ACL connection the kernel already holds is reused and
 * left up, one this call creates is disconnected again.
 * Results merge into @p info (steps already in info->done are skipped).
 * Returns the steps completed by this call.
 */
uint32_t hci_query_info(int fd, int dev_id, const hci_bdaddr_t *addr,
                        uint32_t want, int allow_acl,
                        const hci_query_opts_t *opts, hci_remote_info_t *info);

/** Merge one parsed event into @p info (pure; shared with the tests).
 *  Returns the HCI_INFO_* step the event completed, 0 if none. */
uint32_t hci_info_apply_event(hci_remote_info_t *info, const hci_event_t *ev);

/** Record @p ev's address as the full one when it is @p paged's LAP+UAP
 *  with a NAP (pure; shared with the tests). Returns full_addr_valid. */
uint32_t hci_info_note_addr(hci_remote_info_t *info, const hci_bdaddr_t *paged,
                            const hci_event_t *ev);

/** Steps still needed for a complete result given what @p info holds
 *  (extended pages only when page 0 advertises them). */
uint32_t hci_info_missing(const hci_remote_info_t *info);

#ifdef __cplusplus
}
#endif

#endif /* HCI_INFO_QUERY_H */

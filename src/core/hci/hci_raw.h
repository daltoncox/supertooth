/**
 * @file hci_raw.h
 * @brief Minimal raw HCI access (Linux AF_BLUETOOTH / BTPROTO_HCI) without
 *        libbluetooth: adapter enumeration, command send, event wait.
 *
 * Only what the active features need is defined here. Event parsing is
 * pure (no socket) so it builds and is tested on every platform; the socket
 * functions return -1 / ENOSYS off Linux.
 *
 * Privileges: enumerating adapters works for any user; sending commands on
 * a raw HCI socket needs CAP_NET_RAW (see hci_backend.h for how the app gets
 * it).
 */
#ifndef HCI_RAW_H
#define HCI_RAW_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** BD_ADDR in HCI wire order (b[0] = LAP LSB, b[3] = UAP, b[4..5] = NAP). */
typedef struct {
    uint8_t b[6];
} hci_bdaddr_t;

/** BD_ADDR from LAP/UAP/NAP. */
hci_bdaddr_t hci_bdaddr_make(uint32_t lap, uint8_t uap, uint16_t nap);
/** "NN:NN:UU:LL:LL:LL" (needs 18 bytes). */
void hci_bdaddr_format(const hci_bdaddr_t *a, char *buf, size_t len);

/* ---- Opcodes (OGF << 10 | OCF) ---------------------------------------- */
#define HCI_OP_INQUIRY              0x0401u
#define HCI_OP_INQUIRY_CANCEL       0x0402u
#define HCI_OP_CREATE_CONN          0x0405u
#define HCI_OP_DISCONNECT           0x0406u
#define HCI_OP_CREATE_CONN_CANCEL   0x0408u
#define HCI_OP_REMOTE_NAME_REQ      0x0419u
#define HCI_OP_REMOTE_NAME_CANCEL   0x041Au
#define HCI_OP_READ_REMOTE_FEATURES 0x041Bu
#define HCI_OP_READ_REMOTE_EXT_FEAT 0x041Cu
#define HCI_OP_READ_REMOTE_VERSION  0x041Du
#define HCI_OP_ROLE_DISCOVERY       0x0809u
#define HCI_OP_SWITCH_ROLE          0x080Bu
#define HCI_OP_READ_LOCAL_NAME      0x0C14u
#define HCI_OP_READ_BD_ADDR         0x1009u

/* ---- Events ----------------------------------------------------------- */
#define HCI_EV_INQUIRY_COMPLETE      0x01u
#define HCI_EV_INQUIRY_RESULT        0x02u
#define HCI_EV_CONN_COMPLETE         0x03u
#define HCI_EV_DISCONN_COMPLETE      0x05u
#define HCI_EV_REMOTE_NAME           0x07u
#define HCI_EV_REMOTE_FEATURES       0x0Bu
#define HCI_EV_REMOTE_VERSION        0x0Cu
#define HCI_EV_CMD_COMPLETE          0x0Eu
#define HCI_EV_CMD_STATUS            0x0Fu
#define HCI_EV_ROLE_CHANGE           0x12u
#define HCI_EV_INQUIRY_RESULT_RSSI   0x22u
#define HCI_EV_REMOTE_EXT_FEATURES   0x23u
#define HCI_EV_EXT_INQUIRY_RESULT    0x2Fu

/* Role values (Switch Role / Role Change / Role Discovery). */
#define HCI_ROLE_CENTRAL    0x00u
#define HCI_ROLE_PERIPHERAL 0x01u

/** HCI error code used when a wait times out locally (not a controller
 *  status; 0x22 is "LMP Response Timeout"). */
#define HCI_STATUS_ROLE_CHANGE_NOT_ALLOWED 0x21u
#define HCI_STATUS_LOCAL_TIMEOUT 0xFFu
/** Local I/O failure (socket error). */
#define HCI_STATUS_LOCAL_IO      0xFEu

#define HCI_NAME_MAX 248u

/** One parsed event (only the fields of the events above). */
typedef struct {
    uint8_t code;   /**< HCI_EV_* */
    uint8_t status;
    uint16_t opcode; /**< CMD_STATUS / CMD_COMPLETE */
    uint16_t handle;
    hci_bdaddr_t bdaddr;      /**< CONN_COMPLETE / REMOTE_NAME / ROLE_CHANGE */
    uint8_t role;             /**< ROLE_CHANGE: our new HCI_ROLE_* */
    uint8_t link_type;        /**< CONN_COMPLETE */
    uint8_t page, max_page;   /**< REMOTE_EXT_FEATURES */
    uint8_t features[8];      /**< REMOTE_(EXT_)FEATURES */
    uint8_t lmp_version;      /**< REMOTE_VERSION */
    uint16_t manufacturer;
    uint16_t lmp_subversion;
    char name[HCI_NAME_MAX + 1u]; /**< REMOTE_NAME (NUL-terminated) */
    const uint8_t *ret;       /**< CMD_COMPLETE return parameters (into the buffer) */
    size_t ret_len;
    /** Raw event parameters (into the parsed buffer: valid only while it
     *  is, e.g. inside an hci_wait_event() match callback). */
    const uint8_t *params;
    size_t params_len;
} hci_event_t;

/** Parse an HCI event packet (leading 0x04 packet-type byte included).
 *  Returns 0 on success, -1 if it is not a well-formed event. */
int hci_parse_event(const uint8_t *pkt, size_t len, hci_event_t *ev);

/** Build a command packet (0x01, opcode, plen, params) into @p out;
 *  returns its length, 0 if it does not fit. */
size_t hci_build_command(uint16_t opcode, const void *params, uint8_t plen,
                         uint8_t *out, size_t out_len);

/* ---- Adapters --------------------------------------------------------- */

#define HCI_MAX_ADAPTERS 16u

typedef struct {
    int dev_id;          /**< N of hciN */
    char name[8];        /**< "hci0" */
    hci_bdaddr_t bdaddr;
    int up;              /**< HCI_UP flag */
} hci_adapter_t;

/** Enumerate local adapters (no privileges needed). Returns the count
 *  (0 when none / not Linux), -1 when Bluetooth sockets are unavailable. */
int hci_list_adapters(hci_adapter_t *out, size_t max);

/** Adapter hci@p dev_id's local (friendly) name, e.g. the hostname BlueZ
 *  sets, from the kernel's management interface (its cached copy: no
 *  command reaches the controller). 0 on success, -1 otherwise (@p out
 *  left empty). */
int hci_read_local_name(int dev_id, char *out, size_t len);

/** Current index of the adapter with address @p addr, or -1. Indexes are
 *  not stable: a controller the kernel resets comes back as a new hciN. */
int hci_find_adapter(const hci_bdaddr_t *addr);

/** Wait up to @p timeout_ms for an up adapter with address @p addr;
 *  returns its index or -1. */
int hci_wait_adapter(const hci_bdaddr_t *addr, int timeout_ms);

/** 1 when hci@p dev_id is a USB device with runtime autosuspend enabled
 *  (power/control "auto"); its control file path goes to @p control_path. */
int hci_adapter_autosuspend(int dev_id, char *control_path, size_t len);

/**
 * Make sure hci@p *dev_id answers (Read BD_ADDR, unprivileged). Some USB
 * controllers (e.g. RTL8761B) miss the first command after a long USB
 * autosuspend; the kernel then resets them and they re-register under a
 * new index. With @p addr, that adapter is followed and *@p dev_id updated
 * (*@p was_reset = 1). Returns 0 or an errno. Blocks up to ~15 s.
 */
int hci_wake_adapter(int *dev_id, const hci_bdaddr_t *addr, int *was_reset);

/** Parse "hciN" or "N" into N; -1 on a bad value. */
int hci_parse_dev(const char *arg);

/* ---- Sockets ---------------------------------------------------------- */

/** Open a raw HCI socket bound to @p dev_id; returns an fd or -1 (errno). */
int hci_open_dev(int dev_id);
void hci_close_dev(int fd);

/** Send a command; 0 on success, -1 on error (errno, e.g. EPERM without
 *  CAP_NET_RAW). */
int hci_send_command(int fd, uint16_t opcode, const void *params, uint8_t plen);

/** Predicate deciding whether an event is the one being waited for. */
typedef int (*hci_event_match_fn)(const hci_event_t *ev, void *user);

/**
 * Read events until @p match accepts one or @p timeout_ms elapses.
 * Returns 1 (matched, @p ev filled), 0 on timeout, -1 on a socket error.
 * The socket filter passes every event, so unrelated ones are skipped.
 */
int hci_wait_event(int fd, int timeout_ms, hci_event_match_fn match,
                   void *user, hci_event_t *ev);

/**
 * Send a command and wait for its Command Status (or Command Complete).
 * Returns the controller status (0 = accepted), HCI_STATUS_LOCAL_TIMEOUT or
 * HCI_STATUS_LOCAL_IO. On Command Complete @p ev (optional) holds it.
 */
uint8_t hci_command_sync(int fd, uint16_t opcode, const void *params,
                         uint8_t plen, int timeout_ms, hci_event_t *ev);

/** Handle of an established kernel ACL connection to @p a, or -1 (objects
 *  for links that never came up are ignored). */
int hci_find_acl_handle(int fd, int dev_id, const hci_bdaddr_t *a);

/** The kernel's ACL connection object for @p a (HCIGETCONNINFO). */
typedef struct {
    uint16_t handle;  /**< > 0x0EFF: placeholder, link never came up */
    uint16_t state;   /**< kernel BT_* state */
    uint8_t out;      /**< we initiated it */
} hci_conn_entry_t;

/** 0 and @p out filled when the kernel has an ACL object for @p a, else -1. */
int hci_conn_lookup(int fd, const hci_bdaddr_t *a, hci_conn_entry_t *out);

/**
 * Whether @p c is an object a raw-socket Create Connection left behind:
 * the kernel creates it in state BT_OPEN with a placeholder handle and,
 * when the page fails, never frees it (it only cleans up objects in
 * BT_CONNECT, which its own connects use). Real links have handles
 * <= 0x0EFF and the kernel's own pending connects are BT_CONNECT, so
 * neither ever matches.
 */
int hci_conn_is_leftover(const hci_conn_entry_t *c);

/** Probe that the adapter answers commands (Read BD_ADDR, allowed for any
 *  user, so this does not prove CAP_NET_RAW). 0 = answers,
 *  otherwise an errno-style code (EPERM, ETIMEDOUT, ENETDOWN...). */
int hci_probe_adapter(int fd);

/** Human-readable HCI status (e.g. "Page Timeout"). */
const char *hci_status_str(uint8_t status);

#ifdef __cplusplus
}
#endif

#endif /* HCI_RAW_H */

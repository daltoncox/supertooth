/**
 * @file backend_api.h
 * @brief Opaque C facade between the Qt/QML GUI and the C core.
 *
 * The core headers pull in C99 `_Complex` and <liquid/liquid.h>, which are not
 * valid C++. This facade is the only surface the GUI's C++ side is allowed to
 * include. It exposes only primitive types and opaque pointers; all session
 * lifecycle, frame decoding, and string formatting happens on the C side
 * (compiled as C) and is delivered to the GUI as ready-to-display POD rows.
 *
 * Note: the data crossing this boundary is decoded events/frames, not raw IQ
 * samples. HackRF streaming stays entirely inside the session.
 */
#ifndef BACKEND_API_H
#define BACKEND_API_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Input-type indices for the config-page device-type selector.
 * File replay (1) exists for backend plumbing but is hidden from the GUI. */
#define BACKEND_INPUT_HACKRF 0
#define BACKEND_INPUT_FILE   1
#define BACKEND_INPUT_BLADERF 2
#define BACKEND_INPUT_BIRRIA  3

/* Maximum entries ever returned by backend_live_input_types(). */
#define BACKEND_MAX_LIVE_INPUTS 4
#define BACKEND_INPUT_LABEL_LEN 32

/* Session-type indices mirror ConfigView.qml sessionTypeSelector. */
#define BACKEND_SESSION_HYBRID 0
#define BACKEND_SESSION_BLE    1
#define BACKEND_SESSION_BREDR  2

#define BACKEND_ADDR_TEXT_LEN   32
#define BACKEND_TYPE_TEXT_LEN   32
#define BACKEND_INFO_TEXT_LEN   160
#define BACKEND_TIME_TEXT_LEN   32
#define BACKEND_PROTO_TEXT_LEN  8
#define BACKEND_NAME_TEXT_LEN   72
#define BACKEND_MANUF_TEXT_LEN  96
/* IEEE registry names run to ~110 chars, plus " (XX:XX:XX)". */
#define BACKEND_OUI_TEXT_LEN    128
#define BACKEND_SERVICES_TEXT_LEN 160
#define BACKEND_APPEARANCE_TEXT_LEN 48
#define BACKEND_FLAGS_TEXT_LEN  64
#define BACKEND_COD_TEXT_LEN    96
#define BACKEND_CLOCK_TEXT_LEN  16
#define BACKEND_AFH_TEXT_LEN    80 /* 79 channels + NUL */
#define BACKEND_PHY_TEXT_LEN    96
#define BACKEND_LMP_TEXT_LEN    64
#define BACKEND_BDADDR_TEXT_LEN 48
#define BACKEND_ACTIVE_TEXT_LEN 96
#define BACKEND_DETAIL_KEY_LEN  40
#define BACKEND_DETAIL_VAL_LEN  192
#define BACKEND_DETAIL_MAX      64
#define BACKEND_DETAIL_SECT_LEN 48
#define BACKEND_RAW_MAX_BYTES   512

/**
 * A fully decoded, display-ready row for either a BLE or BR/EDR frame. All
 * strings are NUL-terminated. The callback receives a pointer to a
 * stack-local instance; the receiver must copy out anything it needs before
 * returning.
 */
typedef struct
{
    unsigned long no;
    char time[BACKEND_TIME_TEXT_LEN];
    float rssi_db;            /* Per-frame RSSI in dBr (NaN if invalid). */
    char proto[BACKEND_PROTO_TEXT_LEN];
    unsigned int ch_idx;
    char addr[BACKEND_ADDR_TEXT_LEN];
    char src[BACKEND_ADDR_TEXT_LEN];
    char dst[BACKEND_ADDR_TEXT_LEN];
    char type[BACKEND_TYPE_TEXT_LEN];
    /* BLE advertising address subtype: one of "PUBLIC", "STATIC",
     * "RESOLVABLE", "NONRESOLVABLE", "RESERVED"; "" for non-BLE-adv rows
     * (data-channel PDUs, BR/EDR frames, decode failures). */
    char addr_type[BACKEND_TYPE_TEXT_LEN];
    char info[BACKEND_INFO_TEXT_LEN];

    /* Raw captured on-air bytes (BLE: preamble+AA+PDU; BR/EDR: header FEC + payload). */
    uint8_t  raw[BACKEND_RAW_MAX_BYTES];
    unsigned int raw_len;

    /* Key/value pairs for the Frame Info pane (selected-row detail), each
     * tagged with its section ("Capture", "Header", "AD #1 · Flags", ...). */
    unsigned int detail_count;
    char detail_keys[BACKEND_DETAIL_MAX][BACKEND_DETAIL_KEY_LEN];
    char detail_vals[BACKEND_DETAIL_MAX][BACKEND_DETAIL_VAL_LEN];
    char detail_sects[BACKEND_DETAIL_MAX][BACKEND_DETAIL_SECT_LEN];
    /* Builder state: section applied to the next detail rows, and slots
     * held back (so trailing sections survive a long AD list). */
    char detail_cur_sect[BACKEND_DETAIL_SECT_LEN];
    unsigned int detail_reserve;
} backend_row_t;

typedef void (*backend_row_fn)(const backend_row_t *row, void *user);

/**
 * A polled, display-ready device/connection entity (one row in the device list).
 * Produced by backend_session_poll_entities() from the core registries. All
 * strings are NUL-terminated. The callback receives a pointer valid only for
 * the duration of the call; copy out anything needed.
 */
/** Entity ids: the BR/EDR and LE registries each number their devices and
 * connections from 1 with one counter per protocol, so the protocol goes in
 * the high 32 bits (BACKEND_ID_NS_* << 32 | core id). Unique across
 * protocols, never 0, and exact as a double (QML numbers). */
/** backend_entity_t.kind values the Qt side tests for (entity_kind_t). */
#define BACKEND_KIND_BREDR_DEVICE     0
#define BACKEND_KIND_BREDR_CONNECTION 1
#define BACKEND_KIND_BLE_DEVICE       2
#define BACKEND_KIND_BLE_CONNECTION   3
#define BACKEND_KIND_BREDR_DISCOVERED 4
/** backend_entity_t.lt_slot of a piconet's Central row. */
#define BACKEND_LT_SLOT_CENTRAL 255

#define BACKEND_ID_NS_BREDR 1u
#define BACKEND_ID_NS_LE    2u

/** One packet type seen in a piconet (backend_entity_t.pkt_types). */
#define BACKEND_PKT_TYPE_MAX 32
typedef struct
{
    char     name[16];       /**< "DM1", "2-DH5", "EV3", "Unidentified" */
    uint32_t from_central;   /**< sent by the central */
    uint32_t to_central;     /**< sent by a peripheral */
    unsigned long undirected; /**< direction unknown ("Unidentified": the
                                   header could not be dewhitened) */
} backend_pkt_type_t;

/** backend_pkt_type_t.name of packets whose TYPE is not known yet. */
#define BACKEND_PKT_TYPE_UNIDENTIFIED "Unidentified"

/** backend_entity_t.esco_state values (LT_ADDR rows). */
#define BACKEND_ESCO_NONE        0
#define BACKEND_ESCO_YES         1
#define BACKEND_ESCO_SCO_OR_ESCO 2

typedef struct
{
    uint64_t id;                       /**< stable entity id (see BACKEND_ID_NS_*) */
    int      kind;                    /**< entity_kind_t: 0=BR/EDR dev,
                                          1=BR/EDR connection, 2=BLE dev,
                                          3=BLE connection, 4=BR/EDR
                                          discoverable (HCI inquiry, in no
                                          piconet) */
    char     proto[BACKEND_PROTO_TEXT_LEN];   /**< "BR/EDR" or "LE" */
    char     addr[BACKEND_ADDR_TEXT_LEN];     /**< core addr_str (BR/EDR:
                                                   piconet "0xUULLLLLL") */
    char     bdaddr[BACKEND_BDADDR_TEXT_LEN]; /**< BR/EDR Central: full
                                                   "NN:NN:UU:LL:LL:LL", with
                                                   " (NAP unknown)" when the
                                                   NAP was never seen; "" else */
    char     oui[BACKEND_OUI_TEXT_LEN];     /**< BR/EDR Central with a known
                                                   NAP: IEEE vendor and prefix,
                                                   e.g. "Apple, Inc. (A4:C1:38)";
                                                   "" else */
    char     device[BACKEND_TYPE_TEXT_LEN];   /**< core label */
    char     addr_type[BACKEND_TYPE_TEXT_LEN];/**< BLE address subtype */
    char     name[BACKEND_NAME_TEXT_LEN];     /**< BLE local name, or a BR/EDR
                                                   central's remote name */
    char     manufacturer[BACKEND_MANUF_TEXT_LEN]; /**< BLE manufacturer, or a
                                                   BR/EDR central's LMP one */
    char     services[BACKEND_SERVICES_TEXT_LEN]; /**< merged advertised services */
    char     appearance[BACKEND_APPEARANCE_TEXT_LEN]; /**< GAP appearance */
    char     flags[BACKEND_FLAGS_TEXT_LEN]; /**< AD flags description */
    char     device_class[BACKEND_COD_TEXT_LEN]; /**< Class of Device */
    /* Class of Device split for the detail pane ("" when none). */
    char     cod_major[BACKEND_COD_TEXT_LEN];
    char     cod_minor[BACKEND_COD_TEXT_LEN];
    char     cod_services[BACKEND_SERVICES_TEXT_LEN];
    int8_t   tx_power;                  /**< AD Tx Power dBm */
    int      tx_power_valid;
    float    rssi_db;                  /**< 1 s average RSSI (NaN if invalid) */
    int      rssi_valid;              /**< 0 => no signal yet */
    uint64_t first_seen_ms;
    uint64_t last_seen_ms;
    unsigned long total_packets;
    unsigned int  packet_rate;         /**< packets in the last complete second */
    uint32_t crc_init;              /**< BLE connection CRCInit (0 if not found) */
    int      crc_init_confirmed;    /**< 0 while CRCInit is still unconfirmed */
    unsigned int crc_init_candidates; /**< distinct CRCInit candidates accumulated */
    uint64_t group_id;              /**< BR/EDR piconet linkage: member -> owning
                                         connection's id, connection -> own id,
                                         0 = LE (no group) */
    int      lt_slot;               /**< BR/EDR member: 255 = central, 0..7 =
                                         LT_ADDR; -1 otherwise */
    int      inquiry;               /**< BR/EDR connection row for GIAC/LIAC */
    /* BR/EDR piconet (connection rows): full clock and AFH channel map
     * recovered from the hop sequence. */
    char     bredr_clock[BACKEND_CLOCK_TEXT_LEN]; /**< "0x1234560", "solving" or "--" */
    int      bredr_clock_valid;     /**< full clock locked */
    int      bredr_uap_from_hop;    /**< UAP chosen from hop evidence */
    char     afh_map[BACKEND_AFH_TEXT_LEN]; /**< per channel 0..78: '#' used,
                                         '.' unused, '?' unknown */
    int      afh_used;              /**< channels known used */
    int      afh_unused;            /**< channels known unused */
    char     phy_mix[BACKEND_PHY_TEXT_LEN]; /**< header packets per PHY,
                                         "BR 12, EDR 3M 840" ("--": none) */
    /* Active Info Collection (BR/EDR Central rows: the central's identity
     * queried over the local HCI adapter). */
    int      active_state;          /**< 0 none, 1 pending, 2 querying,
                                         3 complete, 4 gave up */
    char     active_status[BACKEND_ACTIVE_TEXT_LEN]; /**< "" when off */
    char     lmp_version[BACKEND_LMP_TEXT_LEN]; /**< "5.3 (0xc), subversion 0x283" */
    uint8_t  lmp_features[3][8];    /**< LMP feature pages 0..2 */
    int      lmp_pages_valid;       /**< bit p = lmp_features[p] read */
    int      discoverable;          /**< BR/EDR Central that answered an HCI
                                         inquiry (DISCOVERABLE rows are kind 4) */
    /* BR/EDR packet types (header TYPE on a tracked clock): connection
     * rows the whole piconet, Central rows what it sent, LT_ADDR rows the
     * traffic with that LT_ADDR. Only types seen are listed. Connection rows
     * add BACKEND_PKT_TYPE_UNIDENTIFIED for packets heard before (or
     * outside) clock tracking, whose header could not be dewhitened. */
    unsigned int       pkt_type_count;
    backend_pkt_type_t pkt_types[BACKEND_PKT_TYPE_MAX];
    /* BR/EDR LT_ADDR rows: eSCO logical transport (BACKEND_ESCO_*) and its
     * estimated interval in slots (0 unknown). */
    int          esco_state;
    unsigned int esco_interval_slots;
} backend_entity_t;

/** "<3-slot packets> <5-slot packets> ..." for LMP feature page @p page;
 *  returns the number of named bits. */
size_t backend_lmp_features_text(int page, const uint8_t bytes[8], char *out,
                                 size_t cap);

/** A local Bluetooth adapter (for the Active Info adapter selector). */
typedef struct
{
    int  dev_id;      /**< N of hciN */
    char name[16];    /**< "hci0" */
    char addr[18];    /**< "AA:BB:CC:DD:EE:FF" */
    int  up;
} backend_hci_adapter_t;

/** List local adapters (works unprivileged; 0 when none / not Linux). */
size_t backend_list_hci_adapters(backend_hci_adapter_t *out, size_t max);

/**
 * Device-list row as the shared list rules see it (mirrors the core's
 * device_list_node_t): kind / id / group_id / lt_slot / inquiry come from
 * backend_entity_t; the tree flags are outputs.
 */
typedef struct
{
    int      kind;
    uint64_t id;
    uint64_t group_id;
    int      lt_slot;
    int      inquiry;
    int      esco;           /**< LT_ADDR row carrying eSCO (esco_state YES) */
    int      is_last_child;  /**< last member of its piconet (└─) */
    int      has_children;   /**< connection with members beneath it */
} backend_device_node_t;

/** Piconet predicates and in-piconet rank (connection 0, Central 1,
 *  LT_ADDR 2) used to keep a piconet contiguous when sorting. */
int backend_device_is_piconet_connection(const backend_device_node_t *n);
int backend_device_is_piconet_member(const backend_device_node_t *n);
int backend_device_tree_rank(const backend_device_node_t *n);

/** Set the tree flags of @p n rows given in display order. */
void backend_device_assign_tree_flags(backend_device_node_t *const *rows, size_t n);

/** Type column label (static string). */
const char *backend_device_type_label(const backend_device_node_t *n,
                                      const char *addr_type);

/** Identifier column (tree flags must be assigned first). */
void backend_device_identifier(const backend_device_node_t *n, const char *addr,
                               const char *label, const char *name,
                               char *out, size_t cap);

/** Opaque session handle (hides session_t). */
typedef struct backend_session backend_session_t;

backend_session_t *backend_session_create(void);
void backend_session_destroy(backend_session_t *session);

/** Enable verbose backend/session debug logging (channel-processor frame
 *  emits, etc.). Must be called before starting a session. */
void backend_set_debug(int on);

/** Full-clock solving (piconet CLK27 + AFH map from the hop sequence) for
 *  the next run; on by default. */
void backend_session_set_full_clock_solving(backend_session_t *session, int on);

/** LE PHYs to receive in the next run: a mask of BACKEND_LE_PHY_* (0 =
 *  all). */
enum { BACKEND_LE_PHY_1M = 1, BACKEND_LE_PHY_2M = 2, BACKEND_LE_PHY_CODED = 4 };
void backend_session_set_le_phys(backend_session_t *session, unsigned int mask);

/** Inquiry intervals offered for @p discover_interval_s (seconds). */
#define BACKEND_DISCOVER_INTERVALS {10, 30, 60, 120, 300}
#define BACKEND_DISCOVER_INTERVAL_DEFAULT_S 30

/** Active Info Collection for the next BR/EDR / hybrid run: once a
 *  piconet central's UAP is known, ask it over adapter hci@p hci_dev for
 *  its name (@p probe_names, no privileges) and/or its LMP version,
 *  manufacturer and features (@p probe_extended; may show a polkit
 *  prompt). @p probe_discoverable: while no query is due, run an HCI
 *  inquiry every @p discover_interval_s seconds (one of
 *  BACKEND_DISCOVER_INTERVALS) for discoverable devices, known from their
 *  responses (EIR); the probes page them only with @p page_discoverable.
 *  All off by default. */
void backend_session_set_active_info(backend_session_t *session, int probe_names,
                                     int probe_extended, int probe_discoverable,
                                     int page_discoverable,
                                     int discover_interval_s, int hci_dev,
                                     const char *hci_addr);

/** Status callback for the active-info adapter, invoked on the session
 *  worker thread when a run opens it: @p ok 1 = all requested probes on,
 *  2 = partly on (extended info lacked privileges), 0 = unavailable (the
 *  run goes on without it); @p message one line (the access mode, or the
 *  reason). */
typedef void (*backend_status_fn)(int ok, const char *message, void *user);
void backend_session_set_status_cb(backend_session_t *session,
                                   backend_status_fn fn, void *user);

/** Called once per run on the session worker thread when the radio is
 *  streaming (after a possibly slow open/takeover); not called if the run
 *  fails before that. */
typedef void (*backend_started_fn)(void *user);
void backend_session_set_started_cb(backend_session_t *session,
                                    backend_started_fn fn, void *user);

/** BR/EDR access-code bit errors accepted by the next run (0 = exact). */
void backend_session_set_ac_errors(backend_session_t *session,
                                   unsigned int max_ac_errors);

/* RX gain selection for the GUI session runners below. Plain ints (no core
 * headers) so the Qt/C++ side can construct it from QML SpinBox values.
 * Only the fields for the selected input type are used; the rest are
 * ignored. NULL gain pointer = device defaults (same as omitting -g). */
typedef struct
{
    int hackrf_lna;      /* HackRF LNA: 0,8,16,24,32,40 (default 24) */
    int hackrf_vga;      /* HackRF VGA: even 0-62 (default 18) */
    int hackrf_amp;      /* HackRF AMP: 0=off, 1=on (default 0) */
    int bladerf_gain_db; /* bladeRF overall RX gain 0-60 dB (default 30) */
    int birria_lna;      /* BirriaSDR raw LNA code 0-5 */
    int birria_lpf;      /* BirriaSDR raw filter-stage gain code 0-8 */
    int birria_dig;      /* BirriaSDR raw digital gain code 0-12 */
} backend_gain_t;

/** Default BirriaSDR gain codes (the core's), for the QML dropdowns. */
void backend_birria_default_gain(int *lna, int *lpf, int *dig);

/**
 * Start a blocking BLE receive session on the given LE channel window:
 * le_channel_count consecutive LE RF channels (1..40) starting at
 * bottom_le_rf (0..39). The radio tunes a whole-MHz LO at the window
 * center; only advertising RF channels (0/12/39 -> LE 37/38/39) are
 * decoded, data channels stay idle. Values are clamped defensively
 * to what the selected radio can sustain.
 * Blocks until backend_session_request_stop() is called (call from a
 * worker thread). For each decoded frame, @p on_row is invoked on the
 * session worker thread with a populated row.
 *
 * @param input_type  BACKEND_INPUT_HACKRF or BACKEND_INPUT_BLADERF.
 * @param device_id   Radio identifier (NULL = default).
 * @param gain        RX gains (NULL = device defaults).
 * @return 0 on clean stop, negative on failure to start.
 */
int backend_session_run_ble(backend_session_t *session,
                            unsigned int bottom_le_rf,
                            unsigned int le_channel_count,
                            int input_type,
                            const char *device_id,
                            int enforce_crc,
                            const backend_gain_t *gain,
                            backend_row_fn on_row,
                            void *user);

/**
 * Start a blocking BR/EDR (Classic Bluetooth) receive session on the given
 * channel window: channel_count consecutive BR/EDR channels (even, snapped
 * to the staged lane split: 2..20 plus 24,28,32,36,40,42,48,54,60,64,72)
 * starting at bottom_channel (0..78, bottom+count-1 <= 78). Values are
 * clamped defensively. Blocks until backend_session_request_stop() is
 * called (call from a worker thread). For each decoded frame, @p on_row is
 * invoked on the session worker thread with a populated row.
 *
 * @param input_type  BACKEND_INPUT_HACKRF or BACKEND_INPUT_BLADERF.
 * @param device_id   Radio identifier (NULL = default).
 * @param gain        RX gains (NULL = device defaults).
 * @return 0 on clean stop, negative on failure to start.
 */
int backend_session_run_bredr(backend_session_t *session,
                              unsigned int channel_count,
                              unsigned int bottom_channel,
                              int input_type,
                              const char *device_id,
                              const backend_gain_t *gain,
                              backend_row_fn on_row,
                              void *user);

/**
 * Start a blocking hybrid (BR/EDR + BLE) receive session from a single
 * stream covering the configured BR/EDR channel window (channel_count MHz
 * starting at bottom_channel, LO at a half-MHz). When @p enable_ble is
 * non-zero, BLE fans out inside the window from the shared 1 MHz
 * channelizer. Values are clamped/validated defensively. Blocks until backend_session_request_stop() is called
 * (call from a worker thread). Both BR/EDR and BLE decoded frames are
 * delivered through @p on_row.
 *
 * @param input_type  BACKEND_INPUT_HACKRF or BACKEND_INPUT_BLADERF.
 * @param device_id   Radio identifier (NULL = default).
 * @param gain        RX gains (NULL = device defaults).
 * @return 0 on clean stop, negative on failure to start.
 */
int backend_session_run_hybrid(backend_session_t *session,
                               unsigned int channel_count,
                               unsigned int bottom_channel,
                               int enable_ble,
                               int input_type,
                               const char *device_id,
                               int enforce_crc,
                               const backend_gain_t *gain,
                               backend_row_fn on_row,
                               void *user);

/** Request a running session to stop (safe to call from another thread). */
void backend_session_request_stop(backend_session_t *session);

/**
 * Find the default live radio device (first identifier of the first live
 * device type; file replay is skipped). Thin wrapper over
 * session_get_default_device() for the GUI/QML side, which cannot include
 * the core headers.
 * @param out_type_name  Optional buffer for the type name (e.g. "hackrf").
 * @param type_len       Size of @p out_type_name (ignored when NULL).
 * @param out_id         Optional buffer for the NUL-terminated id.
 * @param id_len         Size of @p out_id (ignored when NULL).
 * @return 0 on success, non-zero when no live device is present.
 * All outputs are optional: NULL/0 probes for existence.
 */
int backend_get_default_device(char *out_type_name, size_t type_len,
                               char *out_id, size_t id_len);

/**
 * List the live radio input types compiled into this build (HackRF and/or
 * bladeRF when their backends are enabled; file replay is never included).
 * Shared with the QML device-type selector so a radio disabled via
 * -DENABLE_HACKRF=OFF / -DENABLE_BLADERF=OFF never appears in the GUI.
 * @param out_types  Output array of BACKEND_INPUT_* values (capacity @p max).
 * @param max        Capacity of @p out_types.
 * @return Number of live input types written (0 when none compiled in).
 */
int backend_live_input_types(int *out_types, int max);

/**
 * Human-readable label for a BACKEND_INPUT_* value ("HackRF", "bladeRF",
 * "File"). Used by the QML device-type selector.
 * @return 0 on success, non-zero for unknown input types.
 */
int backend_input_type_label(int input_type, char *out, size_t out_len);

/**
 * Whether adapter hci@p hci_dev is the selected receiver's own Bluetooth
 * controller (a BirriaSDR dongle), which a session takes over. The GUI
 * refuses to start Active Info Collection on it. Check before Start.
 */
int backend_input_owns_hci(int input_type, const char *device_id, int hci_dev);

/**
 * Why the last radio open/configure/start failed, when the backend said
 * (e.g. a refused takeover), else "". Copied into @p out.
 */
void backend_last_radio_error(char *out, size_t out_len);

/**
 * Enumerate device identifiers for a BACKEND_INPUT_* value. Thin wrapper
 * over radio_list_devices() so Qt code never mirrors radio_device_type_t.
 * On success the caller owns the array and must release it with
 * backend_free_device_list(). File input has no enumeration (success with
 * count 0).
 * @return 0 on success, negative on failure.
 */
int backend_list_devices(int input_type, char ***out_identifiers,
                         size_t *out_count);
void backend_free_device_list(char ***identifiers, size_t count);

/**
 * Per-device default capture window, shared with the CLI: the widest
 * window the selected radio sustains (so also the GUI's ceiling).
 */
unsigned int backend_default_bredr_count(int input_type);
unsigned int backend_default_ble_count(int input_type);

/**
 * Valid capture-window channel counts for an input type, ascending
 * (session_supported_counts(): the widths the channelizer stages, clipped
 * to what the radio sustains; e.g. 22 is not offered).
 * @param le_grid  Non-zero for the LE grid, zero for the BR/EDR grid.
 * @param out      Output array (capacity @p max).
 * @return Number of counts written (0 when none valid).
 */
int backend_supported_counts(int input_type, int le_grid,
                             unsigned *out, int max);

/**
 * Snapshot the current device/connection entities from the core registries
 * into @p out (capacity @p max). Returns the number of entities written.
 * Caller provides the buffer; safe to call from the GUI thread while a
 * capture runs (the core getters lock internally).
 */
/**
 * Radio LO and sample rate the session tunes for a window: @p count
 * channels from @p bottom on the LE grid (LE RF indices) or the BR/EDR grid.
 * @return 0 on success, -1 for an out-of-band window.
 */
int backend_compute_tune(int le_grid, unsigned int bottom, unsigned int count,
                         uint32_t *lo_hz, uint32_t *rate_hz);

/** LE channel number (0..39, advertising = 37/38/39) of LE RF index @p rf. */
unsigned int backend_le_channel_for_rf(unsigned int rf);

size_t backend_session_poll_entities(backend_session_t *session,
                                     backend_entity_t *out, size_t max);

/* ---- Device export -------------------------------------------------------
 * A snapshot holds every device-list row with all its fields; it outlives
 * the session, so the list of a stopped session can still be exported. */

#define BACKEND_EXPORT_CSV  0 /**< every scalar field, one row per device */
#define BACKEND_EXPORT_JSON 1 /**< everything, nested data included */
/** Plain text, one unique value per line (device_export.h DEVICE_EXPORT_TXT_*). */
#define BACKEND_EXPORT_TXT_IDENTIFIER 2
#define BACKEND_EXPORT_TXT_BDADDR     3 /**< NN:NN:UU:LL:LL:LL, NAP 00:00 unknown */
#define BACKEND_EXPORT_TXT_LAP        4
#define BACKEND_EXPORT_TXT_ADVA       5

typedef struct backend_device_snapshot backend_device_snapshot_t;

/** Snapshot the session's device list: live while it runs, else the list
 *  as the last run ended (kept at teardown). NULL when there is no session. */
backend_device_snapshot_t *backend_session_snapshot_devices(backend_session_t *session);
size_t backend_device_snapshot_count(const backend_device_snapshot_t *snap);
void backend_device_snapshot_free(backend_device_snapshot_t *snap);

/** Write @p snap to @p path (UTF-8) as BACKEND_EXPORT_*. Returns 0, or -1
 *  with a message in @p err. */
int backend_device_snapshot_export(const backend_device_snapshot_t *snap,
                                   const char *path, int format, char *err,
                                   size_t errcap);

/** Build version string (e.g. "v1.2.3" or a git describe). */
const char *backend_version(void);

#ifdef __cplusplus
}
#endif

#endif /* BACKEND_API_H */

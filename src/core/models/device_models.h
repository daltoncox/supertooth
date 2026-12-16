/**
 * @file device_models.h
 * @brief Protocol-agnostic entity snapshots shared between the core library
 *        and the applications (GUI / CLI).
 *
 * Overview
 * --------
 * The core tracks two classes of radio entity, per protocol:
 *
 *   - Devices    : a single observed radio entity (an LE advertiser, or a
 *                  BR/EDR connection member — central or a specific
 *                  peripheral slot).
 *   - Connections: a network / link relationship (a BR/EDR connection
 *                  identified by LAP, or an LE connection identified by
 *                  access address).
 *
 * Both classes share a common leading field block (ENTITY_COMMON_FIELDS) so
 * an application can merge devices and connections into a single list, copy
 * the common fields in one pass, then branch on `kind` for the class-specific
 * tail. Each protocol also has its own snapshot struct so the field sets stay
 * honest (a connection carries clock / peripheral RSSI that a device never
 * does).
 *
 * Passing convention
 * ------------------
 * Applications poll via the registry getters, supplying a pre-allocated array
 * of the appropriate snapshot struct and a capacity. The core fills the array
 * under the registry lock and returns the number of entries written (capped
 * at the supplied capacity). No heap is allocated on the read path and the
 * structs are plain-old-data, so they are safe to memcpy and own no pointers.
 *
 * Timestamps
 * ----------
 * first_seen_ms / last_seen_ms are epoch milliseconds (system clock at the
 * time the sample was processed). For BR/EDR the core converts the
 * connection's slot clock (rx_clk_1600) to epoch ms via a session-start
 * anchor.
 */

#ifndef DEVICE_MODELS_H
#define DEVICE_MODELS_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ---------------------------------------------------------------------------
 * Entity classification
 * ---------------------------------------------------------------------------*/

typedef enum {
    ENTITY_BREDR_DEVICE = 0,   /**< BR/EDR connection member (central or peripheral). */
    ENTITY_BREDR_CONNECTION,   /**< BR/EDR connection identified by LAP.               */
    ENTITY_BLE_DEVICE,         /**< LE advertiser (broadcasting device).               */
    ENTITY_BLE_CONNECTION,     /**< LE connection (identified by AA).                  */
    ENTITY_BREDR_DISCOVERED,   /**< BR/EDR device found by HCI inquiry, in no piconet. */
} entity_kind_t;

/* ---------------------------------------------------------------------------
 * Shared field block (first member of every snapshot struct)
 * ---------------------------------------------------------------------------*/

/** Address string buffer (e.g. "0x123456" or "A1:B2:C3:D4:E5:F6"). */
#define DEVICE_ADDR_STR_MAX 24u
/** Display label buffer (e.g. "Central", "LT_ADDR 2", "connection", "Advertiser"). */
#define DEVICE_LABEL_MAX    24u
/** BLE local name buffer (truncated if longer). */
#define DEVICE_NAME_MAX     64u
/** BLE advertiser address-type buffer (PUBLIC/STATIC/RESOLVABLE/...). */
#define DEVICE_ADDRTYPE_MAX 16u
/** Manufacturer (Company ID -> name) buffer; SIG names run to ~74 chars. */
#define DEVICE_MANUF_MAX    80u
/** BLE advertised services buffer ("Heart Rate (0x180D), ..."). */
#define DEVICE_SERVICES_MAX 160u
/** BLE appearance buffer ("Watch: Smartwatch (0x00C2)"). */
#define DEVICE_APPEARANCE_MAX 48u
/** BLE flags buffer ("LE-GeneralDisc, BR/EDR-NotSupp"). */
#define DEVICE_FLAGS_MAX    64u
/** BLE Class of Device buffer ("Audio/Video / Headset (services: ...)"). */
#define DEVICE_COD_MAX      96u

#define ENTITY_COMMON_FIELDS \
    uint64_t       id;            /**< device_id or connection_id (stable) */ \
    entity_kind_t  kind;          /**< one of entity_kind_t */ \
    char           addr_str[DEVICE_ADDR_STR_MAX]; \
    char           label[DEVICE_LABEL_MAX]; \
    float          rssi_db;       /**< EMA / most-recent signal */ \
    int            rssi_valid;    /**< 0 => no signal yet (GUI sentinel) */ \
    uint64_t       first_seen_ms; /**< epoch ms, 0 = unknown */ \
    uint64_t       last_seen_ms;  /**< epoch ms, 0 = unknown */ \
    unsigned long  total_packets; /**< packets attributed to this entity */ \
    unsigned int   packet_rate    /**< packets in the last complete second */

/* ---------------------------------------------------------------------------
 * BR/EDR active info (remote identity queried over the local HCI adapter)
 * ---------------------------------------------------------------------------*/

/** Where active info collection stands for a connection's central. */
typedef enum {
    BREDR_REMOTE_INFO_NONE = 0, /**< not queried (feature off / no UAP yet) */
    BREDR_REMOTE_INFO_PENDING,  /**< queued, or waiting for a retry */
    BREDR_REMOTE_INFO_QUERYING, /**< query in flight */
    BREDR_REMOTE_INFO_COMPLETE, /**< everything collected */
    BREDR_REMOTE_INFO_GAVE_UP,  /**< retries exhausted (see have) */
} bredr_remote_info_state_t;

/* bredr_remote_info_t.have bits (same values as HCI_INFO_*). */
#define BREDR_REMOTE_HAVE_NAME         0x01u
#define BREDR_REMOTE_HAVE_FEATURES     0x02u
#define BREDR_REMOTE_HAVE_VERSION      0x04u
#define BREDR_REMOTE_HAVE_EXT_FEATURES 0x08u

#define BREDR_REMOTE_FEATURE_PAGES 3u
#define BREDR_REMOTE_ERROR_MAX     48u

typedef struct {
    int          state;        /**< bredr_remote_info_state_t */
    unsigned int have;         /**< BREDR_REMOTE_HAVE_* collected */
    unsigned int attempts;     /**< queries run so far */
    unsigned int nap_probes;   /**< role-switch queries run for the NAP */
    unsigned int role_switches; /**< FHS-provoking switches so far */
    int          nap_wanted;   /**< still provoking FHS for the NAP */
    uint16_t     nap;          /**< NAP the HCI driver reported (ground truth) */
    int          nap_valid;
    char         name[DEVICE_NAME_MAX];  /**< remote name (UTF-8) */
    uint8_t      lmp_version;  /**< valid with HAVE_VERSION */
    uint16_t     lmp_subversion;
    uint16_t     manufacturer; /**< Bluetooth SIG company id */
    uint8_t      features[BREDR_REMOTE_FEATURE_PAGES][8];
    uint8_t      pages_valid;  /**< bit p = features[p] read */
    uint8_t      max_page;
    char         last_error[BREDR_REMOTE_ERROR_MAX]; /**< latest failure */
} bredr_remote_info_t;

/* bredr_device_snapshot_t.nap_source */
#define BREDR_NAP_UNKNOWN 0 /**< not seen: paging uses 0x0000 */
#define BREDR_NAP_LOCAL   1 /**< a local adapter's own address */
#define BREDR_NAP_FHS     2 /**< from an FHS packet the device sent */
#define BREDR_NAP_HCI     3 /**< reported by the Linux HCI driver (ground truth) */
#define BREDR_NAP_INQUIRY 4 /**< from an HCI inquiry response (ground truth) */

/* ---------------------------------------------------------------------------
 * BR/EDR device (connection member)
 * ---------------------------------------------------------------------------*/

/** bredr_device_snapshot_t.lt_addr of a piconet's central. */
#define BREDR_DEVICE_LT_CENTRAL 255u

typedef struct {
    ENTITY_COMMON_FIELDS;

    uint8_t  lt_addr;       /**< BREDR_DEVICE_LT_CENTRAL, or 0..7 = peripheral */
    uint32_t lap;           /**< 24-bit Lower Address Part */
    uint8_t  uap;           /**< last recovered UAP (sticky on tracking loss) */
    int      uap_valid;

    uint64_t connection_id; /**< owning connection */

    /* Central only (empty otherwise): the remote name from active info
     * collection, or "<adapter name> (hciN)" when a local adapter is the
     * central; manufacturer from the LMP version. */
    char     name[DEVICE_NAME_MAX];
    char     manufacturer[DEVICE_MANUF_MAX];
    int      local_adapter;   /**< central is this machine's adapter */
    /** Central only: NAP, the BD_ADDR part paging never reveals. */
    uint16_t nap;
    int      nap_source;      /**< BREDR_NAP_* */
    char     device_class[DEVICE_COD_MAX]; /**< Class of Device (from an FHS) */
    uint32_t cod;             /**< raw Class of Device, when has_cod */
    int      has_cod;
    /** Central only: its identity from active info collection (state NONE
     *  when off, or when collected for a different UAP). */
    bredr_remote_info_t remote;
    /** Central only: it answered an HCI inquiry (is discoverable). */
    int      discoverable;
    /** Header packets by TYPE key (bredr_packet_key_name()), [direction:
     *  0 sent by the central, 1 by a peripheral]. An LT_ADDR row: its own
     *  traffic both ways; the central: everything it sent. */
    uint32_t type_counts[2][32];
    /** LT_ADDR rows: bredr_esco_state_t, and the eSCO interval in slots
     *  (0 = not estimated). */
    int      esco_state;
    unsigned int esco_interval_slots;
} bredr_device_snapshot_t;

/* ---------------------------------------------------------------------------
 * BR/EDR connection (network / link)
 * ---------------------------------------------------------------------------*/

typedef struct {
    ENTITY_COMMON_FIELDS;

    uint32_t lap;           /**< 24-bit Lower Address Part */
    uint8_t  uap;           /**< last recovered UAP (sticky on tracking loss) */
    int      uap_valid;

    int      clk_known;             /**< nonzero once CLK1-6 established */
    uint8_t  central_clk_1_6;       /**< current central CLK1-6 (0..63), derived */
    int      tracking_state;        /**< clock confidence (-1..5) */

    float    central_rssi;          /**< RSSI for central (CLK1 == 0) */
    int      central_rssi_seen;
    float    peripheral_rssi[8];    /**< RSSI per peripheral LT_ADDR (0..7) */
    int      peripheral_rssi_seen[8];

    int      combined_rssi_seen;    /**< nonzero once any packet RSSI seen */
    float    combined_rssi;         /**< 1 s average over every packet of the
                                         piconet (all members, any clock state) */

    uint64_t central_device_id;     /**< linkage to member device */
    uint64_t peripheral_device_id[8]; /**< linkage to member devices */

    /* Hop sequence (bredr_hop.h). */
    int      hop_state;             /**< 0 idle, 1 searching, 2 full clock locked */
    int      clk27_valid;           /**< nonzero once the full clock is locked */
    uint32_t clk27_1;               /**< central CLK27-1 at the newest packet */
    int      uap_from_hop;          /**< UAP chosen from hop evidence */
    uint8_t  afh_map[79];           /**< per RF channel: 0 unknown, 1 used, 2 unused */
    int      afh_used;              /**< channels known used */
    int      afh_unused;            /**< channels known unused */
    /** An HCI inquiry found a device with this LAP (its UAP is then seeded
     *  from the address, not recovered from traffic). */
    int      discovered;
    /** Header packets by PHY: BR, EDR 2M, EDR 3M, EDR of unknown rate,
     *  unclassified (BREDR_LINK_PHY_* order). */
    unsigned long phy_packets[5];
    int      edr_seen;              /**< any EDR packet: the link uses EDR */
    /** Header packets by TYPE key over every LT_ADDR, [direction] as in
     *  bredr_device_snapshot_t.type_counts. */
    uint32_t type_counts[2][32];
    /** Header packets whose TYPE is not known (bredr_link_t.unidentified_pkts):
     *  mostly those heard before the header could be dewhitened. */
    unsigned long unidentified_pkts;
    /** Bit LT_ADDR set: that LT_ADDR carries eSCO (BREDR_ESCO_YES). */
    uint8_t  esco_lt_mask;
} bredr_connection_snapshot_t;

/* ---------------------------------------------------------------------------
 * BR/EDR discoverable device (found by HCI inquiry, in no tracked piconet)
 * ---------------------------------------------------------------------------*/

typedef struct {
    ENTITY_COMMON_FIELDS;          /**< addr_str: full "NN:NN:UU:LL:LL:LL";
                                        rssi: the adapter's inquiry RSSI;
                                        total_packets: inquiry responses */

    uint32_t lap;
    uint8_t  uap;
    uint16_t nap;
    uint32_t cod;                  /**< Class of Device */
    int      has_cod;
    char     device_class[DEVICE_COD_MAX];
    /** Name: from active info collection, else the inquiry's EIR name. */
    char     name[DEVICE_NAME_MAX];
    char     manufacturer[DEVICE_MANUF_MAX]; /**< from the LMP version */
    int8_t   tx_power;             /**< EIR Tx Power Level dBm */
    int      tx_power_valid;
    /** Identity from active info collection (state NONE when off). */
    bredr_remote_info_t remote;
} bredr_discovered_snapshot_t;

/* ---------------------------------------------------------------------------
 * LE device (advertiser)
 * ---------------------------------------------------------------------------*/

typedef struct {
    ENTITY_COMMON_FIELDS;

    uint64_t adv_addr;      /**< 48-bit advertiser address */
    char     addr_type[DEVICE_ADDRTYPE_MAX];
    char     name[DEVICE_NAME_MAX];        /**< LE local name (if known) */
    char     manufacturer[DEVICE_MANUF_MAX]; /**< AD Company ID name (if known) */
    char     services[DEVICE_SERVICES_MAX]; /**< merged advertised service UUIDs */
    char     appearance[DEVICE_APPEARANCE_MAX]; /**< GAP appearance (if known) */
    char     flags[DEVICE_FLAGS_MAX];     /**< AD flags description (if known) */
    char     device_class[DEVICE_COD_MAX]; /**< Class of Device (if advertised) */
    uint32_t cod;             /**< raw Class of Device, when has_cod */
    int      has_cod;
    int8_t   tx_power;                    /**< AD Tx Power dBm */
    int      tx_power_valid;
} ble_device_snapshot_t;

/* ---------------------------------------------------------------------------
 * LE connection
 * ---------------------------------------------------------------------------*/

typedef struct {
    ENTITY_COMMON_FIELDS;

    uint32_t access_address;       /**< 32-bit connection access address */
    int      crc_init_confirmed;   /**< nonzero once CRCInit proven */
    uint32_t crc_init;             /**< confirmed CRCInit */
    int      state;                /**< collecting / confirmed */
    unsigned int candidate_count;  /**< distinct CRCInit candidates accumulated */

    uint64_t device_id_central;    /**< CONNECT_IND initiator's device row */
    uint64_t device_id_peripheral; /**< CONNECT_IND advertiser's device row */

    /** CRC-valid packets per PHY: LE 1M, LE 2M, Coded S=8, Coded S=2
     *  (BLE_CONN_PHY_*). A link that switched PHY shows both. */
    unsigned long phy_packets[4];
    int last_phy;                  /**< receiver_phy_t of the last valid
                                        packet, -1 before the first */
} ble_connection_snapshot_t;

enum { BLE_CONN_PHY_1M = 0, BLE_CONN_PHY_2M, BLE_CONN_PHY_S8, BLE_CONN_PHY_S2 };

#ifdef __cplusplus
}
#endif

#endif /* DEVICE_MODELS_H */

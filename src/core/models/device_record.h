/**
 * @file models/device_record.h
 * @brief One flattened row of the device list (an LE advertiser or
 *        connection, a BR/EDR piconet or one of its members, or a
 *        discoverable BR/EDR device) with every field the registries keep.
 *
 * Built from the registry snapshots by device_records_collect()
 * (service/device_records.h); read by the GUI device table (through the
 * backend facade) and by the CSV / JSON writers (models/device_export.h).
 * Strings are NUL-terminated UTF-8, "" when unknown.
 */
#ifndef DEVICE_RECORD_H
#define DEVICE_RECORD_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "device_models.h"

#ifdef __cplusplus
extern "C" {
#endif

/** Record ids: protocol namespace in the high 32 bits over the registry's
 *  own id (each registry numbers from 1), so ids are unique across
 *  protocols, never 0, and exact as a double. */
#define DEVICE_RECORD_NS_BREDR 1u
#define DEVICE_RECORD_NS_LE    2u

/** device_record_t.lt_slot of a piconet's Central row. */
#define DEVICE_RECORD_LT_CENTRAL 255
/** device_record_t.lt_slot of rows outside any piconet. */
#define DEVICE_RECORD_LT_NONE    (-1)

/** Packet-type slots: every TYPE key plus "Unidentified". */
#define DEVICE_RECORD_PKT_TYPE_MAX 33u
/** Name of the packet-type slot counting headers not dewhitened yet. */
#define DEVICE_RECORD_PKT_UNIDENTIFIED "Unidentified"

#define DEVICE_RECORD_TEXT_SHORT 32u
#define DEVICE_RECORD_BDADDR_LEN 24u
#define DEVICE_RECORD_OUI_LEN    128u
#define DEVICE_RECORD_MANUF_LEN  96u
#define DEVICE_RECORD_IDENT_LEN  96u
#define DEVICE_RECORD_CLOCK_LEN  16u
#define DEVICE_RECORD_AFH_LEN    80u /* 79 channels + NUL */
#define DEVICE_RECORD_PHY_LEN    96u
#define DEVICE_RECORD_LMP_LEN    64u
#define DEVICE_RECORD_STATUS_LEN 160u

typedef struct
{
    char     name[16];         /**< "DM1", "2-DH5", "EV3", "Unidentified" */
    uint32_t from_central;     /**< sent by the central */
    uint32_t to_central;       /**< sent by a peripheral */
    unsigned long undirected;  /**< direction unknown (Unidentified only) */
} device_record_pkt_type_t;

typedef struct
{
    /* ---- Identity and list placement ---------------------------------- */
    uint64_t      id;          /**< see DEVICE_RECORD_NS_* */
    entity_kind_t kind;
    /** BR/EDR piconet linkage: members carry their piconet's id, the
     *  piconet its own id; 0 outside piconets. */
    uint64_t      group_id;
    /** BR/EDR member: LT_ADDR 0..7 or DEVICE_RECORD_LT_CENTRAL; else
     *  DEVICE_RECORD_LT_NONE. */
    int           lt_slot;
    bool          inquiry;     /**< BR/EDR GIAC/LIAC traffic row */
    char proto[8];                          /**< "BR/EDR" / "LE" */
    char type[DEVICE_RECORD_TEXT_SHORT];    /**< device_list_type_label() */
    char identifier[DEVICE_RECORD_IDENT_LEN]; /**< device-list identifier
                                                 without tree glyphs */
    char label[DEVICE_LABEL_MAX];           /**< registry label */
    char addr[DEVICE_ADDR_STR_MAX];         /**< registry address string
                                                 (BR/EDR: "0xUULLLLLL") */

    /* ---- Addressing ---------------------------------------------------- */
    /** BR/EDR Central / discoverable: "NN:NN:UU:LL:LL:LL" (NAP 00:00 while
     *  unknown, see nap_known). */
    char     bdaddr[DEVICE_RECORD_BDADDR_LEN];
    bool     nap_known;
    int      nap_source;       /**< BREDR_NAP_* */
    char     oui[DEVICE_RECORD_OUI_LEN]; /**< IEEE vendor "(NN:NN:UU)" */
    bool     has_lap;          /**< BR/EDR rows */
    uint32_t lap;
    bool     uap_valid;
    uint8_t  uap;
    uint16_t nap;
    bool     local_adapter;    /**< Central is this machine's adapter */
    bool     discoverable;     /**< answered an HCI inquiry */
    char     addr_type[DEVICE_ADDRTYPE_MAX]; /**< LE advertiser subtype */

    /* ---- Advertised / queried identity --------------------------------- */
    char     name[DEVICE_NAME_MAX];
    char     manufacturer[DEVICE_RECORD_MANUF_LEN];
    char     services[DEVICE_SERVICES_MAX];
    char     appearance[DEVICE_APPEARANCE_MAX];
    char     flags[DEVICE_FLAGS_MAX];
    char     device_class[DEVICE_COD_MAX];
    bool     has_cod;
    uint32_t cod;
    char     cod_major[DEVICE_COD_MAX];
    char     cod_minor[DEVICE_COD_MAX];
    char     cod_services[DEVICE_SERVICES_MAX];
    bool     tx_power_valid;
    int8_t   tx_power;         /**< dBm */

    /* ---- Activity ------------------------------------------------------ */
    bool          rssi_valid;
    float         rssi_db;     /**< 1 s average (inquiry rows: adapter RSSI) */
    uint64_t      first_seen_ms; /**< Unix epoch ms, 0 unknown */
    uint64_t      last_seen_ms;
    unsigned long total_packets; /**< inquiry rows: responses */
    unsigned int  packet_rate;   /**< packets in the last complete second */

    /* ---- LE connection ------------------------------------------------- */
    uint32_t     access_address;
    uint32_t     crc_init;     /**< 0 until found */
    bool         crc_init_confirmed;
    unsigned int crc_init_candidates;
    uint64_t     le_central_id;    /**< CONNECT_IND initiator's row (0 none) */
    uint64_t     le_peripheral_id; /**< CONNECT_IND advertiser's row */

    /* ---- BR/EDR piconet ------------------------------------------------ */
    bool     clk_known;        /**< CLK1-6 established */
    int      tracking_state;   /**< clock confidence (-1..5) */
    int      hop_state;        /**< 0 idle, 1 searching, 2 locked */
    char     bredr_clock[DEVICE_RECORD_CLOCK_LEN]; /**< "0x1234560",
                                                     "solving", "--" */
    bool     clock_locked;     /**< full clock from the hop sequence */
    bool     uap_from_hop;
    char     afh_map[DEVICE_RECORD_AFH_LEN]; /**< '#' used '.' unused '?' */
    int      afh_used;
    int      afh_unused;
    bool     edr_seen;

    /** Packets per PHY (piconet: BR, EDR 2M, EDR 3M, EDR ?, unclassified;
     *  LE connection: 1M, 2M, Coded S=8, Coded S=2), phy_count of them. */
    unsigned long phy_packets[5];
    unsigned int  phy_count;
    char     phy_mix[DEVICE_RECORD_PHY_LEN]; /**< "BR 12, EDR 3M 840", "--" */

    /** Header TYPEs seen (BR/EDR: piconet, Central, LT_ADDR rows). */
    unsigned int             pkt_type_count;
    device_record_pkt_type_t pkt_types[DEVICE_RECORD_PKT_TYPE_MAX];

    /** LT_ADDR rows: bredr_esco_state_t and interval in slots (0 unknown). */
    int          esco_state;
    unsigned int esco_interval_slots;

    /* ---- Active Info Collection (Central / discoverable rows) ---------- */
    int          active_state; /**< bredr_remote_info_state_t */
    char         active_status[DEVICE_RECORD_STATUS_LEN]; /**< "" when off */
    unsigned int active_attempts;
    unsigned int active_role_switches;
    char         active_error[BREDR_REMOTE_ERROR_MAX];
    char         lmp_version[DEVICE_RECORD_LMP_LEN];
    uint8_t      lmp_features[BREDR_REMOTE_FEATURE_PAGES][8];
    unsigned int lmp_pages_valid; /**< bit p = lmp_features[p] read */
} device_record_t;

#ifdef __cplusplus
}
#endif

#endif /* DEVICE_RECORD_H */

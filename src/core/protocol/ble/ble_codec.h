/**
 * @file ble_codec.h
 * @brief Reusable BLE codec helpers shared by framing and packet decode.
 */

#ifndef BLE_CODEC_H
#define BLE_CODEC_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "ble_bitstream_decoder.h"
#include "phy.h"

#ifdef __cplusplus
extern "C" {
#endif

/** CRC-24 polynomial x^24 + x^10 + x^9 + x^6 + x^4 + x^3 + x + 1 (Core Vol 6
 * B 3.1.1), without the x^24 term. */
#define BLE_CRC_POLY 0x65Bu
#define BLE_CRC_MASK 0xFFFFFFu

/* LL PDU header, first byte. */
#define BLE_ADV_HDR_TYPE_MASK 0x0Fu  /**< advertising PDU type */
#define BLE_ADV_HDR_TXADD 0x40u      /**< TxAdd: sender address is random */
#define BLE_ADV_HDR_RXADD 0x80u      /**< RxAdd: receiver address is random */
#define BLE_DATA_HDR_LLID_MASK 0x03u
#define BLE_DATA_HDR_NESN 0x04u
#define BLE_DATA_HDR_SN 0x08u
#define BLE_DATA_HDR_MD 0x10u
#define BLE_DATA_HDR_RFU_MASK 0xE0u

/** XOR the data-whitening sequence for @p channel_index into @p data
 * (whitening and dewhitening are the same operation). */
void ble_dewhiten(uint8_t *data, unsigned int length_bytes, uint8_t channel_index);

/** CRC-24 of @p len bytes (LSB-first air order) from register @p init. */
uint32_t ble_crc_calc(const uint8_t *data, unsigned int len, uint32_t init);

/** Payload length from a dewhitened 2-byte PDU header, clamped to the
 * largest PDU. */
unsigned int ble_payload_length_from_header(const uint8_t header[2]);

/** CRC value of the 3 received CRC bytes (sent MSB first, so each byte is
 * bit-reversed relative to the LSB-first PDU bytes). */
uint32_t ble_extract_crc(const uint8_t crc_bytes[3]);

/**
 * Recover the CRCInit that produces @p rx_crc over a 2-byte header.
 *
 * The BLE CRC is affine in its init value: crc(M, I) = A(M) ^ T_n*I, where
 * T_n is an invertible 24x24 GF(2) matrix that depends only on the message
 * bit length. The inverse of T_16 (2-byte messages, i.e. 0-length LL data
 * PDUs) is built once on first use, so a CRCInit candidate can be recovered
 * from any empty data packet.
 *
 * @param header  Dewhitened 2-byte LL data PDU header (length must be 0
 *                for the result to be meaningful as a CRCInit candidate).
 * @param rx_crc  Received CRC (already byte-reversed via ble_extract_crc).
 * @return        24-bit CRCInit candidate.
 */
uint32_t ble_crc_reverse_init_len2(const uint8_t header[2], uint32_t rx_crc);

/**
 * Recover the CRCInit that produces @p rx_crc over any @p len byte PDU
 * (header + payload, dewhitened) by running the CRC LFSR backward.
 * Equivalent to ble_crc_reverse_init_len2() for len == 2.
 */
uint32_t ble_crc_reverse_init(const uint8_t *pdu, unsigned int len, uint32_t rx_crc);

#define BLE_ADDR_LEN 6u
/** "XX:XX:XX:XX:XX:XX" plus NUL. */
#define BLE_ADDR_STR_LEN 18u
#define BLE_ADV_DATA_MAX_BYTES (BLE_PDU_MAX_BYTES - 2u - BLE_ADDR_LEN)
#define BLE_CONNECT_IND_DATA_MAX_BYTES 22u
#define BLE_RESERVED_PAYLOAD_MAX_BYTES (BLE_PDU_MAX_BYTES - 2u)
#define BLE_LL_PAYLOAD_MAX_BYTES 255u

typedef enum
{
    BLE_ADDR_PUBLIC = 0,
    BLE_ADDR_RANDOM = 1,
} ble_addr_kind_t;

/* Advertising-channel PDU types (4-bit field). Data-channel PDUs are
 * discriminated by ble_packet_t.is_adv_pdu instead of a PDU type. */
typedef enum
{
    BLE_PDU_ADV_IND = 0x00u,
    BLE_PDU_ADV_DIRECT_IND = 0x01u,
    BLE_PDU_ADV_NONCONN_IND = 0x02u,
    BLE_PDU_SCAN_REQ = 0x03u,
    BLE_PDU_SCAN_RSP = 0x04u,
    BLE_PDU_CONNECT_IND = 0x05u,
    BLE_PDU_ADV_SCAN_IND = 0x06u,
    /** Extended advertising (Common Extended Advertising Payload):
     *  ADV_EXT_IND on the primary channels; AUX_ADV_IND, AUX_SCAN_RSP,
     *  AUX_SYNC_IND and AUX_CHAIN_IND on the secondary (data) channels,
     *  all with the advertising AA. AUX_SCAN_REQ and AUX_CONNECT_REQ reuse
     *  the SCAN_REQ and CONNECT_IND types and layouts. */
    BLE_PDU_ADV_EXT_IND = 0x07u,
    BLE_PDU_AUX_CONNECT_RSP = 0x08u,   /**< extended format too */
} ble_pdu_type_t;


typedef struct
{
    uint8_t addr[BLE_ADDR_LEN];
    ble_addr_kind_t kind;
} ble_address_t;

typedef struct
{
    ble_address_t adv_addr;
    uint8_t adv_data[BLE_ADV_DATA_MAX_BYTES];
    uint8_t adv_data_len;
} ble_adv_data_t;

typedef struct
{
    ble_address_t adv_addr;
    ble_address_t target_addr;
} ble_adv_direct_ind_t;

typedef struct
{
    ble_address_t scanner_addr;
    ble_address_t adv_addr;
} ble_adv_scan_req_t;

typedef struct
{
    ble_address_t init_addr;
    ble_address_t adv_addr;
    uint8_t ll_data[BLE_CONNECT_IND_DATA_MAX_BYTES];
    uint8_t ll_data_len;
} ble_adv_connect_ind_t;

typedef struct
{
    uint8_t payload[BLE_RESERVED_PAYLOAD_MAX_BYTES];
    uint8_t payload_len;
} ble_adv_unknown_t;

/** Extended header flags (Core Vol 6 Part B 2.3.4.1). */
enum {
    BLE_EXT_HDR_ADVA = 0x01u,
    BLE_EXT_HDR_TARGETA = 0x02u,
    BLE_EXT_HDR_CTEINFO = 0x04u,
    BLE_EXT_HDR_ADI = 0x08u,
    BLE_EXT_HDR_AUXPTR = 0x10u,
    BLE_EXT_HDR_SYNCINFO = 0x20u,
    BLE_EXT_HDR_TXPOWER = 0x40u,
};

/** Common Extended Advertising Payload. Fields absent from the extended
 *  header have their flag clear in @c flags (a zero-length extended header
 *  has no flags byte: flags = 0). */
typedef struct
{
    uint8_t adv_mode;          /**< 0 non-conn non-scan, 1 connectable, 2 scannable */
    uint8_t flags;             /**< BLE_EXT_HDR_* present */
    ble_address_t adv_addr;    /**< AdvA (flag ADVA) */
    ble_address_t target_addr; /**< TargetA (flag TARGETA) */
    uint16_t adi_did;          /**< ADI: advertising data ID (flag ADI) */
    uint8_t adi_sid;           /**< ADI: advertising set ID */
    uint8_t aux_channel;       /**< AuxPtr: secondary channel index (flag AUXPTR) */
    uint8_t aux_phy;           /**< AuxPtr: 0 = 1M, 1 = 2M, 2 = Coded */
    uint32_t aux_offset_us;    /**< AuxPtr: offset to the aux packet */
    int8_t tx_power;           /**< dBm (flag TXPOWER) */
    uint8_t adv_data[BLE_PDU_MAX_BYTES - 3u];
    uint8_t adv_data_len;
} ble_adv_ext_t;

/** Decoded advertising-channel PDU: header fields + typed payload. */
typedef struct
{
    uint8_t pdu_type;        /* ble_pdu_type_t (4-bit advertising type) */
    uint8_t payload_len;
    ble_addr_kind_t tx_addr_kind;
    ble_addr_kind_t rx_addr_kind;
    union
    {
        ble_adv_data_t adv_ind;
        ble_adv_direct_ind_t adv_direct_ind;
        ble_adv_data_t adv_nonconn_ind;
        ble_adv_scan_req_t scan_req;
        ble_adv_data_t scan_rsp;
        ble_adv_connect_ind_t connect_ind;
        ble_adv_data_t adv_scan_ind;
        ble_adv_ext_t ext;     /* ADV_EXT_IND, AUX_CONNECT_RSP */
        ble_adv_unknown_t unknown;
    } payload;
} ble_adv_pdu_t;

/* ---------------------------------------------------------------------------
 * Addresses and advertising PDU access (shared by tracking / presentation)
 * ---------------------------------------------------------------------------*/

/** Pack a 6-byte (little-endian) address into a 48-bit key. */
uint64_t ble_addr_to_u64(const uint8_t a[BLE_ADDR_LEN]);

/** Format "XX:XX:XX:XX:XX:XX" (most significant byte first). */
void ble_format_addr(char out[BLE_ADDR_STR_LEN], const uint8_t addr[BLE_ADDR_LEN]);

/** Address kind for the device list: "PUBLIC", or for random addresses the
 * subtype from the two most significant bits: "STATIC" (11),
 * "RESOLVABLE" (01), "NONRESOLVABLE" (00) or "RESERVED" (10). */
const char *ble_addr_subtype_name(const ble_address_t *addr);

/**
 * The advertiser's address (AdvA) for any advertising PDU type, NULL for
 * reserved types and extended PDUs without AdvA (ADV_EXT_IND usually leaves
 * it to its AUX_ADV_IND). Unlike the sender, this is the advertiser even when it is
 * the target (AdvA of SCAN_REQ and CONNECT_IND), so every PDU about one
 * advertiser maps to the same device.
 */
const ble_address_t *ble_advertiser_addr(const ble_adv_pdu_t *adv);

/** Advertising-data bytes + length for PDU types that carry them. */
const uint8_t *ble_adv_data_bytes(const ble_adv_pdu_t *adv, unsigned int *len_out);

/* ---------------------------------------------------------------------------
 * Advertising data (AD structures)
 * ---------------------------------------------------------------------------*/

/** AD types used here (Assigned Numbers, "Common Data Types"). */
enum {
    BLE_AD_FLAGS = 0x01,
    BLE_AD_UUID16_INCOMPLETE = 0x02,
    BLE_AD_UUID16_COMPLETE = 0x03,
    BLE_AD_UUID32_INCOMPLETE = 0x04,
    BLE_AD_UUID32_COMPLETE = 0x05,
    BLE_AD_UUID128_INCOMPLETE = 0x06,
    BLE_AD_UUID128_COMPLETE = 0x07,
    BLE_AD_NAME_SHORT = 0x08,
    BLE_AD_NAME_COMPLETE = 0x09,
    BLE_AD_TX_POWER = 0x0A,
    BLE_AD_CLASS_OF_DEVICE = 0x0D,
    BLE_AD_CONN_INTERVAL = 0x12,
    BLE_AD_SOLICIT_UUID16 = 0x14,
    BLE_AD_SOLICIT_UUID128 = 0x15,
    BLE_AD_SERVICE_DATA16 = 0x16,
    BLE_AD_APPEARANCE = 0x19,
    BLE_AD_ADV_INTERVAL = 0x1A,
    BLE_AD_LE_ROLE = 0x1C,
    BLE_AD_SOLICIT_UUID32 = 0x1F,
    BLE_AD_SERVICE_DATA32 = 0x20,
    BLE_AD_SERVICE_DATA128 = 0x21,
    BLE_AD_URI = 0x24,
    BLE_AD_MANUFACTURER = 0xFF,
};

/** One AD structure: type plus its data (excluding the length and type). */
typedef struct
{
    uint8_t type;
    const uint8_t *data;
    unsigned int len;
} ble_ad_struct_t;

/**
 * Iterate the AD structures in @p data. Start with *pos == 0; each call
 * returns the next structure and advances *pos. Returns false at the end,
 * at a zero-length structure (padding) or at one that overruns @p len.
 */
bool ble_ad_next(const uint8_t *data, unsigned int len, unsigned int *pos,
                 ble_ad_struct_t *out);

/** Width in bytes of the UUIDs listed by AD type @p type (service UUID lists
 * and solicitations: 2, 4 or 16), 0 for other types. */
unsigned int ble_ad_uuid_list_width(uint8_t type);

/** Extract local name (shortened/complete) and manufacturer (company of
 * the manufacturer-specific data) from adv data; "" when absent. */
void ble_adv_parse_name_manuf(const uint8_t *data, unsigned int len,
                              char *name_out, size_t name_cap,
                              char *manuf_out, size_t manuf_cap);

/* ---------------------------------------------------------------------------
 * Rich advertising-data info (services, appearance, CoD, flags, ...)
 * ---------------------------------------------------------------------------*/

/** Max 16/32-bit service UUIDs merged per device (lists + solicitation + data). */
#define BLE_ADV_MAX_SERVICES 16u
/** Max 128-bit service UUIDs tracked per device (beyond count, first kept). */
#define BLE_ADV_MAX_SERVICES_128 4u

/** Parsed advertising-data summary for one packet (mergeable across packets). */
typedef struct
{
    /* 16-bit service-class UUIDs (AD 0x02/0x03 + 16-bit solicitation 0x14 +
     * 16-bit service-data 0x16 + BT-base aliases found in 128-bit lists). */
    uint16_t service_uuids[BLE_ADV_MAX_SERVICES];
    uint8_t service_count;
    uint8_t has_complete_list;
    uint8_t has_incomplete_list;
    /* 32-bit service-class UUIDs (AD 0x04/0x05 + 0x1F/0x20). */
    uint32_t service_uuids32[BLE_ADV_MAX_SERVICES];
    uint8_t service32_count;
    /* 128-bit (non-BT-base) service UUIDs: count + first entries for display. */
    uint8_t uuid128[BLE_ADV_MAX_SERVICES_128][16];
    uint8_t uuid128_count;
    unsigned int uuid128_total;
    uint8_t has_service_data;
    uint8_t has_solicitation;

    uint8_t flags;
    uint8_t has_flags;
    int8_t tx_power;
    uint8_t has_tx_power;
    uint16_t appearance;
    uint8_t has_appearance;
    uint32_t cod;               /**< 24-bit Class of Device (AD 0x0D). */
    uint8_t has_cod;
    uint16_t conn_interval_min, conn_interval_max;
    uint8_t has_conn_interval;
    uint16_t adv_interval;
    uint8_t has_adv_interval;
    char uri[64];
    uint8_t le_role;
    uint8_t has_le_role;
} ble_adv_info_t;

/** Parse one packet's advertising data into @p out (zeroed first). */
void ble_adv_parse_info(const uint8_t *data, unsigned int len,
                        ble_adv_info_t *out);

/** Merge @p src into @p dst: union service UUIDs, fill unset scalar fields. */
void ble_adv_info_merge(ble_adv_info_t *dst, const ble_adv_info_t *src);

/** "Heart Rate (0x180D), Battery (0x180F)" or "" when none. */
void ble_adv_info_format_services(const ble_adv_info_t *info,
                                  char *out, size_t cap);

/** "GeneralDisc, BR/EDR-NotSupp" or "" when no flags seen. */
void ble_adv_flags_format(uint8_t flags, char *out, size_t cap);


/** Decoded data-channel (LL) PDU: header fields + raw payload. The payload
 * includes the 4-byte MIC when the link is encrypted (not parsed). */
typedef struct
{
    uint8_t llid;
    uint8_t nesn;
    uint8_t sn;
    uint8_t md;
    uint8_t payload[BLE_LL_PAYLOAD_MAX_BYTES];
    uint8_t payload_len;
} ble_data_pdu_t;

/** A general decoded BLE packet: either an advertising or a data PDU. */
typedef struct
{
    /** Physical-layer modulation/coding, propagated from the captured frame. */
    receiver_phy_t phy;
    uint8_t preamble;
    uint32_t access_address;
    uint32_t crc;
    uint8_t crc_ok;
    /** CRCInit used for this packet: the confirmed per-connection value for
     * data PDUs, BLE_CRC_INIT_ADV for advertising PDUs. */
    uint32_t crc_init;
    uint8_t is_adv_pdu;
    union
    {
        ble_adv_pdu_t adv;
        ble_data_pdu_t data;
    } pdu;
} ble_packet_t;

/** Parsed LLData of a CONNECT_IND PDU (connection parameters). */
typedef struct
{
    uint32_t access_address;
    uint32_t crc_init;   /* 24-bit */
    uint8_t window_size;
    uint16_t window_offset;
    uint16_t interval;
    uint16_t latency;
    uint16_t timeout;
    uint8_t channel_map[5];
    uint8_t hop_increment;
    uint8_t sleep_clock_accuracy;
} ble_connect_ind_params_t;

/** Parse the 22-byte LLData of a CONNECT_IND PDU. Returns 0 on success,
 * -1 on NULL input. */
int ble_connect_ind_parse(const uint8_t ll_data[BLE_CONNECT_IND_DATA_MAX_BYTES],
                          ble_connect_ind_params_t *out);

/** Dewhiten and parse @p frame received on LE channel @p channel_index.
 * Advertising CRCs are checked here; data frames keep the frame's stamp.
 * Returns 0 on success, -1 on a malformed frame. */
int ble_decode_frame(const ble_frame_t *frame,
                     uint8_t channel_index,
                     ble_packet_t *out);

/** 1 when @p pkt passed its CRC check, else 0. */
int ble_verify_crc(const ble_packet_t *pkt);

#ifdef __cplusplus
}
#endif

#endif /* BLE_CODEC_H */

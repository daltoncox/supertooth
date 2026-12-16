/**
 * @file ble_display.c
 * @brief Human-readable BLE packet printing (CLI full view).
 */

#include "ble_display.h"

#include "bt_assigned_numbers.h"
#include "bt_bits.h"
#include "phy.h"

#include <inttypes.h>
#include <stdio.h>

#define RAND_ADDR_STATIC 0x03u
#define RAND_ADDR_RPA 0x01u /* top two address bits, Core Vol 6 Part B 1.3 */
#define RAND_ADDR_NRPA 0x00u

const char *ble_pdu_type_desc(uint8_t pdu_type)
{
    switch (pdu_type & BLE_ADV_HDR_TYPE_MASK)
    {
    case BLE_PDU_ADV_IND:
        return "Connectable Undirected Advertising";
    case BLE_PDU_ADV_DIRECT_IND:
        return "Connectable Directed Advertising";
    case BLE_PDU_ADV_NONCONN_IND:
        return "Non-Connectable Undirected Advertising";
    case BLE_PDU_SCAN_REQ:
        return "Scan Request";
    case BLE_PDU_SCAN_RSP:
        return "Scan Response";
    case BLE_PDU_CONNECT_IND:
        return "Connect Request";
    case BLE_PDU_ADV_SCAN_IND:
        return "Scannable Undirected Advertising";
    case BLE_PDU_ADV_EXT_IND:
        return "Extended Advertising";
    case BLE_PDU_AUX_CONNECT_RSP:
        return "Aux Connect Response";
    default:
        return "Reserved/Unknown";
    }
}

void ble_format_phy_mix(const unsigned long phy_packets[4], char *out,
                        size_t cap)
{
    if (!out || cap == 0u)
        return;
    static const char *const names[4] = {"1M", "2M", "Coded S=8", "Coded S=2"};
    size_t len = 0u;
    out[0] = '\0';
    for (unsigned int i = 0u; phy_packets && i < 4u; i++)
    {
        if (!phy_packets[i] || len >= cap)
            continue;
        int w = snprintf(out + len, cap - len, "%s%s %lu", len ? ", " : "",
                         names[i], phy_packets[i]);
        if (w > 0)
            len += (size_t)w;
    }
    if (!len)
        snprintf(out, cap, "--");
}

const char *ble_llid_name(uint8_t llid)
{
    switch (llid & BLE_DATA_HDR_LLID_MASK)
    {
    case 0x01u:
        return "CONT";
    case 0x02u:
        return "START";
    case 0x03u:
        return "CTRL";
    default:
        return "RFU";
    }
}

static void print_ble_addr(const ble_address_t *addr)
{
    if (!addr)
        return;

    char buf[BLE_ADDR_STR_LEN];
    ble_format_addr(buf, addr->addr);
    fputs(buf, stdout);

    if (addr->kind == BLE_ADDR_RANDOM)
    {
        uint8_t subtype = (addr->addr[5] >> 6) & 0x03u;
        const char *desc;
        switch (subtype)
        {
        case RAND_ADDR_STATIC:
            desc = "Random Static";
            break;
        case RAND_ADDR_RPA:
            desc = "Random Private Resolvable";
            break;
        case RAND_ADDR_NRPA:
            desc = "Random Private Non-Resolvable";
            break;
        default:
            desc = "Random (Reserved)";
            break;
        }
        printf(" (%s)", desc);
        return;
    }

    printf(" (Public)");
}

/* " XX XX ..." */
static void print_hex(const uint8_t *data, unsigned int len)
{
    for (unsigned int i = 0; i < len; i++)
        printf(" %02X", data[i]);
}

static void print_adv_data(const uint8_t *data, unsigned int len)
{
    if (len == 0u)
    {
        printf("AdvData  : (none)\n");
        return;
    }

    printf("AdvData  :");
    print_hex(data, len);
    printf("\n");

    unsigned int pos = 0u;
    ble_ad_struct_t ad;
    while (ble_ad_next(data, len, &pos, &ad))
    {
        const uint8_t *d = ad.data;

        printf("├─ Type  : 0x%02X (%s)\n", ad.type, bt_assigned_ad_type_name(ad.type));
        printf("├─ Data  :");
        if (ad.len > 0u)
            print_hex(d, ad.len);
        else
            printf(" (none)");
        printf("\n");

        if (ad.type == BLE_AD_MANUFACTURER && ad.len >= 2u)
        {
            uint16_t cid = bt_le16(d);
            printf("Manuf    : %s (0x%04X)\n", bt_assigned_company_name(cid), cid);
        }

        /* Resolve service UUIDs to names inline. */
        unsigned int width = ble_ad_uuid_list_width(ad.type);
        for (unsigned int j = 0; width && j + width <= ad.len; j += width)
        {
            if (width == 2u)
            {
                uint16_t uuid = bt_le16(d + j);
                printf("Service  : %s (0x%04X)\n",
                       bt_assigned_service_uuid_name(uuid), uuid);
            }
            else if (width == 4u)
            {
                printf("Service  : 0x%08X\n", bt_le32(d + j));
            }
            else
            {
                char uuid[BT_UUID128_STR_LEN];
                bt_format_uuid128(d + j, uuid);
                printf("Service  : %s\n", uuid);
            }
        }
        if (ad.type == BLE_AD_FLAGS && ad.len >= 1u)
        {
            char flags[64];
            ble_adv_flags_format(d[0], flags, sizeof(flags));
            printf("Flags    : %s (0x%02X)\n", flags, d[0]);
        }
        if (ad.type == BLE_AD_TX_POWER && ad.len >= 1u)
            printf("Tx Power : %d dBm\n", (int)(int8_t)d[0]);
        if (ad.type == BLE_AD_APPEARANCE && ad.len >= 2u)
        {
            char app_str[48];
            bt_assigned_appearance_format(bt_le16(d), app_str, sizeof(app_str));
            printf("Appear   : %s\n", app_str);
        }
        if (ad.type == BLE_AD_CLASS_OF_DEVICE && ad.len >= 3u)
        {
            uint32_t cod = bt_le24(d);
            char cod_str[96];
            bt_cod_format(cod, cod_str, sizeof(cod_str));
            printf("CoD      : %s (0x%06X)\n", cod_str, cod);
        }
    }
}

const char *ble_pdu_type_name(uint8_t pdu_type)
{
    switch (pdu_type & BLE_ADV_HDR_TYPE_MASK)
    {
    case BLE_PDU_ADV_IND:
        return "ADV_IND";
    case BLE_PDU_ADV_DIRECT_IND:
        return "ADV_DIRECT_IND";
    case BLE_PDU_ADV_NONCONN_IND:
        return "ADV_NONCONN_IND";
    case BLE_PDU_SCAN_REQ:
        return "SCAN_REQ";
    case BLE_PDU_SCAN_RSP:
        return "SCAN_RSP";
    case BLE_PDU_CONNECT_IND:
        return "CONNECT_IND";
    case BLE_PDU_ADV_SCAN_IND:
        return "ADV_SCAN_IND";
    case BLE_PDU_ADV_EXT_IND:
        return "ADV_EXT_IND";
    case BLE_PDU_AUX_CONNECT_RSP:
        return "AUX_CONNECT_RSP";
    default:
        return "RESERVED";
    }
}

static void ble_print_adv_pdu(const ble_packet_t *pkt)
{
    const ble_adv_pdu_t *adv = &pkt->pdu.adv;

    printf("[BLE Advertising Packet]\n");
    printf("PHY      : %s\n", receiver_phy_name(pkt->phy));
    printf("AA       : 0x%08" PRIX32 "\n", pkt->access_address);
    printf("PDU Type : %u [%s] (%s)\n",
           (unsigned int)(adv->pdu_type & BLE_ADV_HDR_TYPE_MASK),
           ble_pdu_type_name(adv->pdu_type),
           ble_pdu_type_desc(adv->pdu_type));

    switch (adv->pdu_type & BLE_ADV_HDR_TYPE_MASK)
    {
    case BLE_PDU_ADV_IND:
        printf("AdvA     : ");
        print_ble_addr(&adv->payload.adv_ind.adv_addr);
        printf("\n");
        print_adv_data(adv->payload.adv_ind.adv_data,
                       adv->payload.adv_ind.adv_data_len);
        break;
    case BLE_PDU_ADV_DIRECT_IND:
        printf("AdvA     : ");
        print_ble_addr(&adv->payload.adv_direct_ind.adv_addr);
        printf("\n");
        printf("TargetA  : ");
        print_ble_addr(&adv->payload.adv_direct_ind.target_addr);
        printf("\n");
        break;
    case BLE_PDU_ADV_NONCONN_IND:
        printf("AdvA     : ");
        print_ble_addr(&adv->payload.adv_nonconn_ind.adv_addr);
        printf("\n");
        print_adv_data(adv->payload.adv_nonconn_ind.adv_data,
                       adv->payload.adv_nonconn_ind.adv_data_len);
        break;
    case BLE_PDU_SCAN_REQ:
        printf("ScanA    : ");
        print_ble_addr(&adv->payload.scan_req.scanner_addr);
        printf("\n");
        printf("AdvA     : ");
        print_ble_addr(&adv->payload.scan_req.adv_addr);
        printf("\n");
        break;
    case BLE_PDU_SCAN_RSP:
        printf("AdvA     : ");
        print_ble_addr(&adv->payload.scan_rsp.adv_addr);
        printf("\n");
        print_adv_data(adv->payload.scan_rsp.adv_data,
                       adv->payload.scan_rsp.adv_data_len);
        break;
    case BLE_PDU_CONNECT_IND:
        printf("InitA    : ");
        print_ble_addr(&adv->payload.connect_ind.init_addr);
        printf("\n");
        printf("AdvA     : ");
        print_ble_addr(&adv->payload.connect_ind.adv_addr);
        printf("\n");
        break;
    case BLE_PDU_ADV_SCAN_IND:
        printf("AdvA     : ");
        print_ble_addr(&adv->payload.adv_scan_ind.adv_addr);
        printf("\n");
        print_adv_data(adv->payload.adv_scan_ind.adv_data,
                       adv->payload.adv_scan_ind.adv_data_len);
        break;
    case BLE_PDU_ADV_EXT_IND:
    case BLE_PDU_AUX_CONNECT_RSP:
    {
        const ble_adv_ext_t *e = &adv->payload.ext;
        static const char *modes[] = {"non-connectable", "connectable",
                                      "scannable", "reserved"};
        printf("AdvMode  : %s\n", modes[e->adv_mode & 3u]);
        if (e->flags & BLE_EXT_HDR_ADVA)
        {
            printf("AdvA     : ");
            print_ble_addr(&e->adv_addr);
            printf("\n");
        }
        if (e->flags & BLE_EXT_HDR_TARGETA)
        {
            printf("TargetA  : ");
            print_ble_addr(&e->target_addr);
            printf("\n");
        }
        if (e->flags & BLE_EXT_HDR_ADI)
            printf("ADI      : SID %u, DID 0x%03X\n", e->adi_sid, e->adi_did);
        if (e->flags & BLE_EXT_HDR_AUXPTR)
        {
            static const char *phys[] = {"1M", "2M", "Coded", "reserved"};
            printf("AuxPtr   : channel %u, LE %s, +%u us\n", e->aux_channel,
                   e->aux_phy < 3u ? phys[e->aux_phy] : phys[3], e->aux_offset_us);
        }
        if (e->flags & BLE_EXT_HDR_TXPOWER)
            printf("TxPower  : %d dBm\n", e->tx_power);
        if (e->adv_data_len)
            print_adv_data(e->adv_data, e->adv_data_len);
        break;
    }
    default:
        printf("Payload  :");
        print_hex(adv->payload.unknown.payload, adv->payload.unknown.payload_len);
        printf("\n");
        break;
    }

    printf("CRC      : 0x%06" PRIX32 " [%s]\n",
           pkt->crc,
           ble_verify_crc(pkt) ? "PASS" : "FAIL");
}

static void ble_print_data_pdu(const ble_packet_t *pkt)
{
    const ble_data_pdu_t *data = &pkt->pdu.data;

    printf("[BLE Data Packet]\n");
    printf("PHY      : %s\n", receiver_phy_name(pkt->phy));
    printf("AA       : 0x%08" PRIX32 "\n", pkt->access_address);
    printf("CRCInit  : 0x%06" PRIX32 "\n", pkt->crc_init);
    printf("LLID     : %u [%s]\n",
           (unsigned int)data->llid, ble_llid_name(data->llid));
    printf("NESN     : %u\n", (unsigned int)data->nesn);
    printf("SN       : %u\n", (unsigned int)data->sn);
    printf("MD       : %u\n", (unsigned int)data->md);
    printf("Length   : %u\n", (unsigned int)data->payload_len);
    if (data->payload_len == 0u)
    {
        printf("Payload  : (empty)\n");
    }
    else
    {
        printf("Payload  :");
        print_hex(data->payload, data->payload_len);
        printf("\n");
    }
    printf("CRC      : 0x%06" PRIX32 " [%s]\n",
           pkt->crc,
           ble_verify_crc(pkt) ? "PASS" : "FAIL");
}

void ble_print_packet(const ble_packet_t *pkt)
{
    if (!pkt)
        return;

    if (!pkt->is_adv_pdu)
    {
        ble_print_data_pdu(pkt);
        return;
    }

    ble_print_adv_pdu(pkt);
}

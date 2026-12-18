/**
 * @file ble_codec.c
 * @brief BLE codec helpers extracted from the PHY/framing state machine.
 */

#include "ble_codec.h"

#include <pthread.h>
#include <stdio.h>
#include <string.h>

#include "bt_assigned_numbers.h"
#include "bt_bits.h"

static void ble_copy_address(ble_address_t *out,
                             const uint8_t *src,
                             ble_addr_kind_t kind)
{
    if (!out || !src)
        return;

    memcpy(out->addr, src, BLE_ADDR_LEN);
    out->kind = kind;
}

static void ble_decode_adv_data(ble_adv_data_t *out,
                                const uint8_t *payload,
                                unsigned int payload_len,
                                ble_addr_kind_t addr_kind)
{
    if (!payload || payload_len < BLE_ADDR_LEN)
        return;

    ble_copy_address(&out->adv_addr, payload, addr_kind);

    unsigned int adv_data_len = payload_len - BLE_ADDR_LEN;
    if (adv_data_len > sizeof(out->adv_data))
        adv_data_len = sizeof(out->adv_data);
    memcpy(out->adv_data, payload + BLE_ADDR_LEN, adv_data_len);
    out->adv_data_len = (uint8_t)adv_data_len;
}

static void ble_decode_adv_direct_ind(ble_adv_direct_ind_t *out,
                                      const uint8_t *payload,
                                      unsigned int payload_len,
                                      ble_addr_kind_t tx_kind,
                                      ble_addr_kind_t rx_kind)
{
    if (!payload || payload_len < (2u * BLE_ADDR_LEN))
        return;

    ble_copy_address(&out->adv_addr, payload, tx_kind);
    ble_copy_address(&out->target_addr, payload + BLE_ADDR_LEN, rx_kind);
}

static void ble_decode_adv_scan_req(ble_adv_scan_req_t *out,
                                    const uint8_t *payload,
                                    unsigned int payload_len,
                                    ble_addr_kind_t tx_kind,
                                    ble_addr_kind_t rx_kind)
{
    if (!payload || payload_len < (2u * BLE_ADDR_LEN))
        return;

    ble_copy_address(&out->scanner_addr, payload, tx_kind);
    ble_copy_address(&out->adv_addr, payload + BLE_ADDR_LEN, rx_kind);
}

static void ble_decode_adv_connect_ind(ble_adv_connect_ind_t *out,
                                       const uint8_t *payload,
                                       unsigned int payload_len,
                                       ble_addr_kind_t tx_kind,
                                       ble_addr_kind_t rx_kind)
{
    if (!payload || payload_len < (2u * BLE_ADDR_LEN))
        return;

    ble_copy_address(&out->init_addr, payload, tx_kind);
    ble_copy_address(&out->adv_addr, payload + BLE_ADDR_LEN, rx_kind);

    unsigned int ll_data_len = payload_len - (2u * BLE_ADDR_LEN);
    if (ll_data_len > sizeof(out->ll_data))
        ll_data_len = sizeof(out->ll_data);
    memcpy(out->ll_data, payload + (2u * BLE_ADDR_LEN), ll_data_len);
    out->ll_data_len = (uint8_t)ll_data_len;
}

/* Common Extended Advertising Payload: ExtHdrLen | AdvMode, the extended
 * header (flags, then the flagged fields in order, then ACAD), AdvData.
 * Returns -1 when the declared fields do not fit (the PDU then decodes as
 * an unknown payload). */
static int ble_decode_adv_ext(ble_adv_ext_t *out, const uint8_t *payload,
                              unsigned int payload_len,
                              ble_addr_kind_t tx_kind, ble_addr_kind_t rx_kind)
{
    memset(out, 0, sizeof(*out));
    if (payload_len < 1u)
        return -1;
    const unsigned int hdr_len = payload[0] & 0x3Fu;
    out->adv_mode = (uint8_t)(payload[0] >> 6u);
    if (1u + hdr_len > payload_len)
        return -1;
    if (hdr_len > 0u)
    {
        const uint8_t *h = &payload[1];
        const uint8_t flags = h[0];
        unsigned int pos = 1u;
        static const struct { uint8_t flag; uint8_t len; } fields[] = {
            {BLE_EXT_HDR_ADVA, 6u}, {BLE_EXT_HDR_TARGETA, 6u},
            {BLE_EXT_HDR_CTEINFO, 1u}, {BLE_EXT_HDR_ADI, 2u},
            {BLE_EXT_HDR_AUXPTR, 3u}, {BLE_EXT_HDR_SYNCINFO, 18u},
            {BLE_EXT_HDR_TXPOWER, 1u},
        };
        for (unsigned int i = 0u; i < sizeof(fields) / sizeof(fields[0]); i++)
        {
            if (!(flags & fields[i].flag))
                continue;
            if (pos + fields[i].len > hdr_len)
                return -1;
            const uint8_t *f = &h[pos];
            switch (fields[i].flag)
            {
            case BLE_EXT_HDR_ADVA:
                memcpy(out->adv_addr.addr, f, BLE_ADDR_LEN);
                out->adv_addr.kind = tx_kind;
                break;
            case BLE_EXT_HDR_TARGETA:
                memcpy(out->target_addr.addr, f, BLE_ADDR_LEN);
                out->target_addr.kind = rx_kind;
                break;
            case BLE_EXT_HDR_ADI:
                out->adi_did = (uint16_t)(f[0] | ((f[1] & 0x0Fu) << 8u));
                out->adi_sid = (uint8_t)(f[1] >> 4u);
                break;
            case BLE_EXT_HDR_AUXPTR:
                out->aux_channel = f[0] & 0x3Fu;
                out->aux_offset_us =
                    (uint32_t)(f[1] | ((f[2] & 0x1Fu) << 8u)) *
                    ((f[0] & 0x80u) ? 300u : 30u);
                out->aux_phy = (uint8_t)(f[2] >> 5u);
                break;
            case BLE_EXT_HDR_TXPOWER:
                out->tx_power = (int8_t)f[0];
                break;
            default:
                break;
            }
            pos += fields[i].len;
        }
        out->flags = flags & 0x7Fu;
    }
    const unsigned int data_len = payload_len - 1u - hdr_len;
    memcpy(out->adv_data, &payload[1u + hdr_len], data_len);
    out->adv_data_len = (uint8_t)data_len;
    return 0;
}

static void ble_decode_adv_unknown(ble_adv_unknown_t *out,
                                   const uint8_t *payload,
                                   unsigned int payload_len)
{
    if (!payload)
        return;

    if (payload_len > sizeof(out->payload))
        payload_len = sizeof(out->payload);
    memcpy(out->payload, payload, payload_len);
    out->payload_len = (uint8_t)payload_len;
}

static void ble_decode_data_pdu(ble_data_pdu_t *out,
                                const uint8_t *dewhitened,
                                unsigned int payload_len)
{
    uint8_t b0 = dewhitened[0];
    out->llid = b0 & BLE_DATA_HDR_LLID_MASK;
    out->nesn = (b0 & BLE_DATA_HDR_NESN) ? 1u : 0u;
    out->sn = (b0 & BLE_DATA_HDR_SN) ? 1u : 0u;
    out->md = (b0 & BLE_DATA_HDR_MD) ? 1u : 0u;

    if (payload_len > sizeof(out->payload))
        payload_len = sizeof(out->payload);
    if (payload_len > 0u)
        memcpy(out->payload, &dewhitened[2], payload_len);
    out->payload_len = (uint8_t)payload_len;
}

void ble_dewhiten(uint8_t *data, unsigned int length_bytes, uint8_t channel_index)
{
    uint8_t lfsr = (channel_index & 0x3Fu) | 0x40u;

    for (unsigned int byte_idx = 0; byte_idx < length_bytes; byte_idx++)
    {
        for (unsigned int bit_idx = 0; bit_idx < 8u; bit_idx++)
        {
            uint8_t out_bit = lfsr & 0x01u;
            data[byte_idx] ^= (uint8_t)(out_bit << bit_idx);
            lfsr ^= (uint8_t)(out_bit << 3u);
            lfsr >>= 1u;
            lfsr |= (uint8_t)(out_bit << 6u);
        }
    }
}

uint32_t ble_crc_calc(const uint8_t *data, unsigned int len, uint32_t init)
{
    uint32_t crc = init & BLE_CRC_MASK;

    for (unsigned int i = 0; i < len; i++)
    {
        for (unsigned int bit = 0; bit < 8u; bit++)
        {
            uint8_t d = (uint8_t)((data[i] >> bit) & 1u);
            uint8_t fb = (uint8_t)(((crc >> 23u) ^ d) & 1u);
            crc = (crc << 1u) & BLE_CRC_MASK;
            if (fb)
                crc ^= BLE_CRC_POLY;
        }
    }

    return crc;
}

unsigned int ble_payload_length_from_header(const uint8_t header[2])
{
    unsigned int payload_len = header[1];
    if (payload_len > (BLE_PDU_MAX_BYTES - 2u))
        payload_len = BLE_PDU_MAX_BYTES - 2u;
    return payload_len;
}

uint32_t ble_extract_crc(const uint8_t crc_bytes[3])
{
    return ((uint32_t)bt_reverse8(crc_bytes[0]) << 16u) |
           ((uint32_t)bt_reverse8(crc_bytes[1]) << 8u) |
           (uint32_t)bt_reverse8(crc_bytes[2]);
}

/* ---------------------------------------------------------------------------
 * CRCInit recovery
 *
 * The CRC register update is linear over GF(2) in (init, data), so for a
 * fixed message length crc(M, I) = A(M) ^ T*I with A(M) = crc(M, 0) and T an
 * invertible 24x24 GF(2) matrix (a power of the LFSR companion matrix).
 * s_t16_inv_rows holds the rows of T^-1 for 16-bit (2-byte) messages, built
 * by Gauss-Jordan over GF(2) from the columns crc(zero, 2, 1<<k).
 * ---------------------------------------------------------------------------*/

static uint32_t s_t16_inv_rows[24];
static pthread_once_t s_t16_once = PTHREAD_ONCE_INIT;

static uint8_t ble_parity32(uint32_t v)
{
    v ^= v >> 16u;
    v ^= v >> 8u;
    v ^= v >> 4u;
    v &= 0xFu;
    return (uint8_t)((0x6996u >> v) & 1u);
}

static void ble_crc_tables_build(void)
{
    static const uint8_t zero2[2] = {0u, 0u};
    uint32_t left[24];   /* rows of T (bit k of row r: coeff of init bit k
                            in crc bit r) */
    uint32_t right[24];  /* augmented identity, becomes T^-1 */

    for (unsigned int r = 0; r < 24u; r++)
    {
        left[r] = 0u;
        right[r] = 1u << r;
    }
    for (unsigned int k = 0; k < 24u; k++)
    {
        uint32_t col = ble_crc_calc(zero2, 2u, 1u << k);
        for (unsigned int r = 0; r < 24u; r++)
            if ((col >> r) & 1u)
                left[r] |= 1u << k;
    }

    for (unsigned int col = 0; col < 24u; col++)
    {
        unsigned int pivot = col;
        while (pivot < 24u && !((left[pivot] >> col) & 1u))
            pivot++;
        if (pivot >= 24u)
            return;   /* singular: cannot happen for this LFSR */
        if (pivot != col)
        {
            uint32_t tmp;
            tmp = left[col]; left[col] = left[pivot]; left[pivot] = tmp;
            tmp = right[col]; right[col] = right[pivot]; right[pivot] = tmp;
        }
        for (unsigned int r = 0; r < 24u; r++)
        {
            if (r != col && ((left[r] >> col) & 1u))
            {
                left[r] ^= left[col];
                right[r] ^= right[col];
            }
        }
    }

    memcpy(s_t16_inv_rows, right, sizeof(s_t16_inv_rows));
}

uint32_t ble_crc_reverse_init_len2(const uint8_t header[2], uint32_t rx_crc)
{
    if (!header)
        return 0u;
    pthread_once(&s_t16_once, ble_crc_tables_build);

    uint32_t y = (rx_crc ^ ble_crc_calc(header, 2u, 0u)) & BLE_CRC_MASK;
    uint32_t init = 0u;
    for (unsigned int r = 0; r < 24u; r++)
        if (ble_parity32(s_t16_inv_rows[r] & y))
            init |= 1u << r;
    return init;
}

uint32_t ble_crc_reverse_init(const uint8_t *pdu, unsigned int len, uint32_t rx_crc)
{
    if (!pdu && len)
        return 0u;

    /* Unwind ble_crc_calc() one bit at a time, last bit first. The forward
     * step is crc' = (crc << 1) ^ (fb ? POLY : 0) with fb = crc[23] ^ d.
     * POLY has bit 0 set and the shift clears bit 0, so fb = crc'[0];
     * then crc[22:0] = (crc' ^ fb*POLY) >> 1 and crc[23] = fb ^ d. */
    uint32_t crc = rx_crc & BLE_CRC_MASK;
    for (unsigned int i = len; i-- > 0u;)
    {
        for (unsigned int bit = 8u; bit-- > 0u;)
        {
            uint32_t d = (uint32_t)((pdu[i] >> bit) & 1u);
            uint32_t fb = crc & 1u;
            if (fb)
                crc ^= BLE_CRC_POLY;
            crc = (crc >> 1u) | ((fb ^ d) << 23u);
        }
    }
    return crc & BLE_CRC_MASK;
}

int ble_connect_ind_parse(const uint8_t ll_data[BLE_CONNECT_IND_DATA_MAX_BYTES],
                          ble_connect_ind_params_t *out)
{
    if (!ll_data || !out)
        return -1;

    memset(out, 0, sizeof(*out));
    out->access_address = bt_le32(&ll_data[0]);
    out->crc_init = bt_le24(&ll_data[4]);
    out->window_size = ll_data[7];
    out->window_offset = bt_le16(&ll_data[8]);
    out->interval = bt_le16(&ll_data[10]);
    out->latency = bt_le16(&ll_data[12]);
    out->timeout = bt_le16(&ll_data[14]);
    memcpy(out->channel_map, &ll_data[16], sizeof(out->channel_map));
    out->hop_increment = ll_data[21] & 0x1Fu;
    out->sleep_clock_accuracy = (uint8_t)((ll_data[21] >> 5u) & 0x07u);
    return 0;
}

int ble_decode_frame(const ble_frame_t *frame,
                     uint8_t channel_index,
                     ble_packet_t *out)
{
    if (!frame || !out || frame->raw_pdu_bytes < (2u + BLE_CRC_BYTES) ||
        frame->raw_pdu_bytes > (BLE_PDU_MAX_BYTES + BLE_CRC_BYTES))
        return -1;

    unsigned int total_bytes = frame->raw_pdu_bytes;
    unsigned int pdu_bytes = total_bytes - BLE_CRC_BYTES;
    uint8_t dewhitened[BLE_PDU_MAX_BYTES + BLE_CRC_BYTES];
    memcpy(dewhitened, frame->raw_pdu, total_bytes);
    ble_dewhiten(dewhitened, total_bytes, channel_index);

    memset(out, 0, sizeof(*out));
    out->phy = frame->phy;
    out->preamble = frame->preamble;
    out->access_address = frame->access_address;
    out->crc = ble_extract_crc(&dewhitened[pdu_bytes]);

    unsigned int payload_len = ble_payload_length_from_header(dewhitened);
    if (payload_len > (pdu_bytes - 2u))
        payload_len = pdu_bytes - 2u;

    if (frame->kind == BLE_FRAME_DATA)
    {
        /* Data frames are CRC-gated by the registry: trust its stamp and
         * the confirmed per-connection CRCInit it recorded. */
        out->is_adv_pdu = 0u;
        out->crc_init = frame->crc_init;
        out->crc_ok = frame->crc_ok;
        ble_decode_data_pdu(&out->pdu.data, dewhitened, payload_len);
        return 0;
    }

    out->is_adv_pdu = 1u;
    out->crc_init = BLE_CRC_INIT_ADV;
    out->pdu.adv.pdu_type = dewhitened[0] & BLE_ADV_HDR_TYPE_MASK;
    out->pdu.adv.tx_addr_kind =
        (dewhitened[0] & BLE_ADV_HDR_TXADD) ? BLE_ADDR_RANDOM : BLE_ADDR_PUBLIC;
    out->pdu.adv.rx_addr_kind =
        (dewhitened[0] & BLE_ADV_HDR_RXADD) ? BLE_ADDR_RANDOM : BLE_ADDR_PUBLIC;
    out->pdu.adv.payload_len = (uint8_t)payload_len;

    uint32_t computed_crc =
        ble_crc_calc(dewhitened, 2u + payload_len, BLE_CRC_INIT_ADV);
    out->crc_ok = (computed_crc == (out->crc & BLE_CRC_MASK)) ? 1u : 0u;

    const uint8_t *payload = &dewhitened[2];
    switch (out->pdu.adv.pdu_type)
    {
    case BLE_PDU_ADV_IND:
        ble_decode_adv_data(&out->pdu.adv.payload.adv_ind, payload, payload_len,
                            out->pdu.adv.tx_addr_kind);
        break;
    case BLE_PDU_ADV_DIRECT_IND:
        ble_decode_adv_direct_ind(&out->pdu.adv.payload.adv_direct_ind, payload,
                                  payload_len, out->pdu.adv.tx_addr_kind,
                                  out->pdu.adv.rx_addr_kind);
        break;
    case BLE_PDU_ADV_NONCONN_IND:
        ble_decode_adv_data(&out->pdu.adv.payload.adv_nonconn_ind, payload,
                            payload_len, out->pdu.adv.tx_addr_kind);
        break;
    case BLE_PDU_SCAN_REQ:
        ble_decode_adv_scan_req(&out->pdu.adv.payload.scan_req, payload,
                                payload_len, out->pdu.adv.tx_addr_kind,
                                out->pdu.adv.rx_addr_kind);
        break;
    case BLE_PDU_SCAN_RSP:
        ble_decode_adv_data(&out->pdu.adv.payload.scan_rsp, payload, payload_len,
                            out->pdu.adv.tx_addr_kind);
        break;
    case BLE_PDU_CONNECT_IND:
        ble_decode_adv_connect_ind(&out->pdu.adv.payload.connect_ind, payload,
                                   payload_len, out->pdu.adv.tx_addr_kind,
                                   out->pdu.adv.rx_addr_kind);
        break;
    case BLE_PDU_ADV_SCAN_IND:
        ble_decode_adv_data(&out->pdu.adv.payload.adv_scan_ind, payload,
                            payload_len, out->pdu.adv.tx_addr_kind);
        break;
    case BLE_PDU_ADV_EXT_IND:
    case BLE_PDU_AUX_CONNECT_RSP:
        if (ble_decode_adv_ext(&out->pdu.adv.payload.ext, payload, payload_len,
                               out->pdu.adv.tx_addr_kind,
                               out->pdu.adv.rx_addr_kind) == 0)
            break;
        /* malformed extended header: keep the raw payload */
        out->pdu.adv.pdu_type = (uint8_t)0x0Fu;
        ble_decode_adv_unknown(&out->pdu.adv.payload.unknown, payload, payload_len);
        break;
    default:
        ble_decode_adv_unknown(&out->pdu.adv.payload.unknown, payload, payload_len);
        break;
    }

    return 0;
}

int ble_verify_crc(const ble_packet_t *pkt)
{
    return pkt ? (pkt->crc_ok ? 1 : 0) : 0;
}

/* ---------------------------------------------------------------------------
 * Advertising PDU access helpers
 * ---------------------------------------------------------------------------*/

uint64_t ble_addr_to_u64(const uint8_t a[BLE_ADDR_LEN])
{
    uint64_t v = 0;
    for (unsigned int i = 0; i < BLE_ADDR_LEN; i++)
        v |= (uint64_t)a[i] << (8u * i);
    return v;
}

void ble_format_addr(char out[BLE_ADDR_STR_LEN], const uint8_t addr[BLE_ADDR_LEN])
{
    snprintf(out, BLE_ADDR_STR_LEN, "%02X:%02X:%02X:%02X:%02X:%02X",
             addr[5], addr[4], addr[3], addr[2], addr[1], addr[0]);
}

const char *ble_addr_subtype_name(const ble_address_t *addr)
{
    if (!addr)
        return "";
    if (addr->kind == BLE_ADDR_PUBLIC)
        return "PUBLIC";
    switch ((addr->addr[5] >> 6) & 0x03u)
    {
    case 0x03u: return "STATIC";
    case 0x02u: return "RESERVED";
    case 0x01u: return "RESOLVABLE";
    default:    return "NONRESOLVABLE";
    }
}

const ble_address_t *ble_advertiser_addr(const ble_adv_pdu_t *adv)
{
    if (!adv)
        return NULL;
    switch (adv->pdu_type) {
        case BLE_PDU_ADV_IND:         return &adv->payload.adv_ind.adv_addr;
        case BLE_PDU_ADV_NONCONN_IND: return &adv->payload.adv_nonconn_ind.adv_addr;
        case BLE_PDU_ADV_SCAN_IND:    return &adv->payload.adv_scan_ind.adv_addr;
        case BLE_PDU_SCAN_RSP:        return &adv->payload.scan_rsp.adv_addr;
        case BLE_PDU_ADV_DIRECT_IND:  return &adv->payload.adv_direct_ind.adv_addr;
        case BLE_PDU_SCAN_REQ:        return &adv->payload.scan_req.adv_addr;
        case BLE_PDU_CONNECT_IND:     return &adv->payload.connect_ind.adv_addr;
        case BLE_PDU_ADV_EXT_IND:
        case BLE_PDU_AUX_CONNECT_RSP:
            return (adv->payload.ext.flags & BLE_EXT_HDR_ADVA)
                       ? &adv->payload.ext.adv_addr : NULL;
        default:                      return NULL;
    }
}

const uint8_t *ble_adv_data_bytes(const ble_adv_pdu_t *adv, unsigned int *len_out)
{
    if (!adv || !len_out)
        return NULL;
    switch (adv->pdu_type) {
        case BLE_PDU_ADV_IND:         *len_out = adv->payload.adv_ind.adv_data_len; return adv->payload.adv_ind.adv_data;
        case BLE_PDU_ADV_NONCONN_IND: *len_out = adv->payload.adv_nonconn_ind.adv_data_len; return adv->payload.adv_nonconn_ind.adv_data;
        case BLE_PDU_ADV_SCAN_IND:    *len_out = adv->payload.adv_scan_ind.adv_data_len; return adv->payload.adv_scan_ind.adv_data;
        case BLE_PDU_SCAN_RSP:        *len_out = adv->payload.scan_rsp.adv_data_len; return adv->payload.scan_rsp.adv_data;
        case BLE_PDU_ADV_EXT_IND:     *len_out = adv->payload.ext.adv_data_len; return adv->payload.ext.adv_data;
        default:                      *len_out = 0; return NULL;
    }
}

bool ble_ad_next(const uint8_t *data, unsigned int len, unsigned int *pos,
                 ble_ad_struct_t *out)
{
    if (!data || !pos || !out || *pos + 1u >= len)
        return false;
    unsigned int ad_len = data[*pos];
    if (ad_len == 0u || *pos + 1u + ad_len > len)
        return false;
    out->type = data[*pos + 1u];
    out->data = &data[*pos + 2u];
    out->len = ad_len - 1u;
    *pos += 1u + ad_len;
    return true;
}

unsigned int ble_ad_uuid_list_width(uint8_t type)
{
    switch (type)
    {
    case BLE_AD_UUID16_INCOMPLETE:
    case BLE_AD_UUID16_COMPLETE:
    case BLE_AD_SOLICIT_UUID16:
        return 2u;
    case BLE_AD_UUID32_INCOMPLETE:
    case BLE_AD_UUID32_COMPLETE:
    case BLE_AD_SOLICIT_UUID32:
        return 4u;
    case BLE_AD_UUID128_INCOMPLETE:
    case BLE_AD_UUID128_COMPLETE:
    case BLE_AD_SOLICIT_UUID128:
        return 16u;
    default:
        return 0u;
    }
}

void ble_adv_parse_name_manuf(const uint8_t *data, unsigned int len,
                              char *name_out, size_t name_cap,
                              char *manuf_out, size_t manuf_cap)
{
    if (name_cap)  name_out[0] = '\0';
    if (manuf_cap) manuf_out[0] = '\0';

    unsigned int pos = 0u;
    ble_ad_struct_t ad;
    while (ble_ad_next(data, len, &pos, &ad)) {
        if ((ad.type == BLE_AD_NAME_SHORT || ad.type == BLE_AD_NAME_COMPLETE) &&
            name_cap) {
            size_t n = ad.len < name_cap - 1 ? ad.len : name_cap - 1;
            memcpy(name_out, ad.data, n);
            name_out[n] = '\0';
        } else if (ad.type == BLE_AD_MANUFACTURER && ad.len >= 2 && manuf_cap) {
            const char *mn = bt_assigned_company_name(bt_le16(ad.data));
            if (mn)
                snprintf(manuf_out, manuf_cap, "%s", mn);
        }
    }
}

/* ---------------------------------------------------------------------------
 * Rich advertising-data info
 * ---------------------------------------------------------------------------*/

/** Extract the 16-bit alias from a 128-bit UUID that uses the Bluetooth Base
 * UUID (0000XXXX-0000-1000-8000-00805F9B34FB). On air the 128-bit UUID is
 * little-endian, so a BT-base alias looks like
 * FB 34 9B 5F 80 00 00 80 00 10 00 00 XX XX 00 00. */
static int ble_uuid128_base_alias(const uint8_t u[16], uint16_t *alias_out)
{
    if (u[0] != 0xFB || u[1] != 0x34 || u[2] != 0x9B || u[3] != 0x5F ||
        u[4] != 0x80 || u[5] != 0x00 || u[6] != 0x00 || u[7] != 0x80 ||
        u[8] != 0x00 || u[9] != 0x10 || u[10] != 0x00 || u[11] != 0x00 ||
        u[14] != 0x00 || u[15] != 0x00)
        return 0;
    if (alias_out)
        *alias_out = bt_le16(&u[12]);
    return 1;
}

static void ble_info_add_uuid16(ble_adv_info_t *out, uint16_t uuid)
{
    for (unsigned int i = 0; i < out->service_count; i++)
        if (out->service_uuids[i] == uuid)
            return;
    if (out->service_count < BLE_ADV_MAX_SERVICES)
        out->service_uuids[out->service_count++] = uuid;
}

static void ble_info_add_uuid32(ble_adv_info_t *out, uint32_t uuid)
{
    for (unsigned int i = 0; i < out->service32_count; i++)
        if (out->service_uuids32[i] == uuid)
            return;
    if (out->service32_count < BLE_ADV_MAX_SERVICES)
        out->service_uuids32[out->service32_count++] = uuid;
}

static void ble_info_add_uuid128(ble_adv_info_t *out, const uint8_t u[16])
{
    uint16_t alias = 0u;
    if (ble_uuid128_base_alias(u, &alias)) {
        ble_info_add_uuid16(out, alias);
        return;
    }
    out->uuid128_total++;
    for (unsigned int i = 0; i < out->uuid128_count; i++)
        if (memcmp(out->uuid128[i], u, 16) == 0)
            return;
    if (out->uuid128_count < BLE_ADV_MAX_SERVICES_128)
        memcpy(out->uuid128[out->uuid128_count++], u, 16);
}

/* Add every UUID of a @p width-byte UUID list. */
static void ble_info_add_uuid_list(ble_adv_info_t *out, const ble_ad_struct_t *ad,
                                   unsigned int width)
{
    for (unsigned int k = 0; k + width <= ad->len; k += width)
    {
        if (width == 2u)
            ble_info_add_uuid16(out, bt_le16(ad->data + k));
        else if (width == 4u)
            ble_info_add_uuid32(out, bt_le32(ad->data + k));
        else
            ble_info_add_uuid128(out, ad->data + k);
    }
}

void ble_adv_parse_info(const uint8_t *data, unsigned int len,
                        ble_adv_info_t *out)
{
    if (!out)
        return;
    memset(out, 0, sizeof(*out));

    unsigned int pos = 0u;
    ble_ad_struct_t ad;
    while (ble_ad_next(data, len, &pos, &ad)) {
        const uint8_t *d = ad.data;
        unsigned int width = ble_ad_uuid_list_width(ad.type);
        if (width) {
            switch (ad.type) {
            case BLE_AD_UUID16_INCOMPLETE:
            case BLE_AD_UUID32_INCOMPLETE:
            case BLE_AD_UUID128_INCOMPLETE:
                out->has_incomplete_list = 1;
                break;
            case BLE_AD_UUID16_COMPLETE:
            case BLE_AD_UUID32_COMPLETE:
            case BLE_AD_UUID128_COMPLETE:
                out->has_complete_list = 1;
                break;
            default:
                out->has_solicitation = 1;
                break;
            }
            ble_info_add_uuid_list(out, &ad, width);
            continue;
        }
        switch (ad.type) {
        case BLE_AD_FLAGS:
            if (ad.len >= 1) {
                out->flags = d[0];
                out->has_flags = 1;
            }
            break;
        case BLE_AD_TX_POWER:
            if (ad.len >= 1) {
                out->tx_power = (int8_t)d[0];
                out->has_tx_power = 1;
            }
            break;
        case BLE_AD_CLASS_OF_DEVICE:
            if (ad.len >= 3) {
                out->cod = bt_le24(d);
                out->has_cod = 1;
            }
            break;
        case BLE_AD_CONN_INTERVAL:
            if (ad.len >= 4) {
                out->conn_interval_min = bt_le16(d);
                out->conn_interval_max = bt_le16(d + 2);
                out->has_conn_interval = 1;
            }
            break;
        case BLE_AD_SERVICE_DATA16:
            if (ad.len >= 2) {
                out->has_service_data = 1;
                ble_info_add_uuid16(out, bt_le16(d));
            }
            break;
        case BLE_AD_SERVICE_DATA32:
            if (ad.len >= 4) {
                out->has_service_data = 1;
                ble_info_add_uuid32(out, bt_le32(d));
            }
            break;
        case BLE_AD_SERVICE_DATA128:
            if (ad.len >= 16) {
                out->has_service_data = 1;
                ble_info_add_uuid128(out, d);
            }
            break;
        case BLE_AD_APPEARANCE:
            if (ad.len >= 2) {
                out->appearance = bt_le16(d);
                out->has_appearance = 1;
            }
            break;
        case BLE_AD_ADV_INTERVAL:
            if (ad.len >= 2) {
                out->adv_interval = bt_le16(d);
                out->has_adv_interval = 1;
            }
            break;
        case BLE_AD_LE_ROLE:
            if (ad.len >= 1) {
                out->le_role = d[0];
                out->has_le_role = 1;
            }
            break;
        case BLE_AD_URI:
            if (ad.len > 0) {
                size_t n = ad.len < sizeof(out->uri) - 1 ? ad.len : sizeof(out->uri) - 1;
                for (size_t k = 0; k < n; k++) {
                    char c = (char)d[k];
                    out->uri[k] = (c >= 0x20 && c < 0x7f) ? c : '.';
                }
                out->uri[n] = '\0';
            }
            break;
        default:
            break;
        }
    }
}

void ble_adv_info_merge(ble_adv_info_t *dst, const ble_adv_info_t *src)
{
    if (!dst || !src)
        return;
    for (unsigned int i = 0; i < src->service_count; i++)
        ble_info_add_uuid16(dst, src->service_uuids[i]);
    for (unsigned int i = 0; i < src->service32_count; i++)
        ble_info_add_uuid32(dst, src->service_uuids32[i]);
    for (unsigned int i = 0; i < src->uuid128_count; i++)
        ble_info_add_uuid128(dst, src->uuid128[i]);
    /* Count 128-bit UUIDs seen in packets whose first-N store already held
     * the same values: keep the max total so the "+N more" hint is stable. */
    if (src->uuid128_total > dst->uuid128_total)
        dst->uuid128_total = src->uuid128_total;
    dst->has_complete_list |= src->has_complete_list;
    dst->has_incomplete_list |= src->has_incomplete_list;
    dst->has_service_data |= src->has_service_data;
    dst->has_solicitation |= src->has_solicitation;
    if (src->has_flags && !dst->has_flags) {
        dst->flags = src->flags;
        dst->has_flags = 1;
    }
    if (src->has_tx_power && !dst->has_tx_power) {
        dst->tx_power = src->tx_power;
        dst->has_tx_power = 1;
    }
    if (src->has_appearance && !dst->has_appearance) {
        dst->appearance = src->appearance;
        dst->has_appearance = 1;
    }
    if (src->has_cod && !dst->has_cod) {
        dst->cod = src->cod;
        dst->has_cod = 1;
    }
    if (src->has_conn_interval && !dst->has_conn_interval) {
        dst->conn_interval_min = src->conn_interval_min;
        dst->conn_interval_max = src->conn_interval_max;
        dst->has_conn_interval = 1;
    }
    if (src->has_adv_interval && !dst->has_adv_interval) {
        dst->adv_interval = src->adv_interval;
        dst->has_adv_interval = 1;
    }
    if (src->has_le_role && !dst->has_le_role) {
        dst->le_role = src->le_role;
        dst->has_le_role = 1;
    }
    if (!dst->uri[0] && src->uri[0]) {
        strncpy(dst->uri, src->uri, sizeof(dst->uri) - 1);
        dst->uri[sizeof(dst->uri) - 1] = '\0';
    }
}

/* Append ", item" (or "item" first) to @p out at *pos, truncating at cap. */
static void list_append(char *out, size_t cap, size_t *pos, const char *item)
{
    if (*pos >= cap)
        return;
    int w = snprintf(out + *pos, cap - *pos, "%s%s", *pos ? ", " : "", item);
    if (w > 0)
        *pos += (size_t)w;
}

void ble_adv_info_format_services(const ble_adv_info_t *info,
                                  char *out, size_t cap)
{
    if (!out || cap == 0u)
        return;
    out[0] = '\0';
    if (!info)
        return;
    size_t pos = 0u;
    for (unsigned int i = 0; i < info->service_count; i++) {
        uint16_t u = info->service_uuids[i];
        const char *nm = bt_assigned_service_uuid_name(u);
        char item[96];
        if (nm && strcmp(nm, "Unknown") != 0)
            snprintf(item, sizeof(item), "%s (0x%04X)", nm, u);
        else
            snprintf(item, sizeof(item), "0x%04X", u);
        list_append(out, cap, &pos, item);
    }
    for (unsigned int i = 0; i < info->service32_count; i++) {
        char item[16];
        snprintf(item, sizeof(item), "0x%08X", info->service_uuids32[i]);
        list_append(out, cap, &pos, item);
    }
    if (info->uuid128_total > 0) {
        char item[96];
        int n;
        if (info->uuid128_total > info->uuid128_count)
            n = snprintf(item, sizeof(item), "+%u custom 128-bit",
                         info->uuid128_total - info->uuid128_count);
        else
            n = snprintf(item, sizeof(item), "%u custom 128-bit",
                         info->uuid128_total);
        /* Show the first stored 128-bit UUID in full. */
        if (info->uuid128_count > 0 && n > 0 && (size_t)n < sizeof(item)) {
            char first[BT_UUID128_STR_LEN];
            bt_format_uuid128(info->uuid128[0], first);
            snprintf(item + n, sizeof(item) - (size_t)n, " [%s%s]", first,
                     info->uuid128_total > 1 ? ", ..." : "");
        }
        list_append(out, cap, &pos, item);
    }
}

void ble_adv_flags_format(uint8_t flags, char *out, size_t cap)
{
    if (!out || cap == 0u)
        return;
    out[0] = '\0';
    size_t pos = 0u;
    static const char *const names[] = {
        "LE-LimitedDisc", "LE-GeneralDisc", "BR/EDR-NotSupp",
        "Simul-LE/BR-Ctrl", "Simul-LE/BR-Host",
    };
    for (unsigned int bit = 0; bit < sizeof(names) / sizeof(names[0]); bit++)
        if ((flags >> bit) & 1u)
            list_append(out, cap, &pos, names[bit]);
    if (!out[0])
        snprintf(out, cap, "0x%02X", flags);
}


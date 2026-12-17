/**
 * @file backend_api.c
 * @brief C-side implementation of the GUI facade. Compiled as C so it may
 *        freely include liquid/complex/core headers.
 */
#include "backend_api.h"

#include <stdarg.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <inttypes.h>

#include "session.h"
#include "receive_event_models.h"
#include "ble_bitstream_decoder.h"
#include "ble_codec.h"
#include "ble_display.h"
#include "bredr_bitstream_decoder.h"
#include "bredr_codec.h"
#include "bredr_display.h"
#include "bredr_fhs.h"
#include "bt_assigned_numbers.h"
#include "bt_bits.h"
#include "bt_lmp.h"
#include "bt_oui.h"
#include "hci_raw.h"
#include "device_list.h"
#include "radio_common.h"
#include "version.h"

_Static_assert(BACKEND_KIND_BREDR_DEVICE == (int)ENTITY_BREDR_DEVICE &&
               BACKEND_KIND_BREDR_DISCOVERED == (int)ENTITY_BREDR_DISCOVERED &&
               BACKEND_LT_SLOT_CENTRAL == (int)BREDR_DEVICE_LT_CENTRAL,
               "backend kind constants must match the core");

struct backend_session
{
    session_t *session;
    backend_row_fn      on_row;
    void               *user;
    unsigned long       packet_count;
    int                 enforce_crc;   /* drop BLE frames whose CRC fails */
    uint8_t             max_ac_errors; /* BR/EDR access-code bit errors accepted */
    int                 full_clock_solving; /* hop-sequence CLK27 / AFH map */
    unsigned int        le_phys;       /* LE_PHY_MASK_*, 0 = all */
    unsigned int        probes;             /* SESSION_PROBE_* */
    unsigned int        discover_interval_s;
    int                 hci_dev;
    char                hci_addr[18];  /* preferred: follows index changes */
    backend_status_fn   status_cb;
    void               *status_user;
    backend_started_fn  started_cb;
    void               *started_user;
};

/* GUI-wide backend debug flag; set via backend_set_debug() (driven by the
 * --debug CLI argument) and applied to every session_config_t below. */
static int g_gui_debug = 0;

/* Map a BACKEND_INPUT_* index to a radio device type. FILE input is the
 * caller's responsibility (device id = capture path); unknown indices fall
 * back to the default live type. Disabled backends are never returned. */
static radio_device_type_t backend_device_for_input(int input_type)
{
    if (input_type == BACKEND_INPUT_FILE)
        return RADIO_DEVICE_FILE;
#if HAVE_BLADERF
    if (input_type == BACKEND_INPUT_BLADERF)
        return RADIO_DEVICE_BLADERF;
#endif
#if HAVE_BIRRIASDR
    if (input_type == BACKEND_INPUT_BIRRIA)
        return RADIO_DEVICE_BIRRIA;
#endif
#if HAVE_HACKRF
    if (input_type == BACKEND_INPUT_HACKRF)
        return RADIO_DEVICE_HACKRF;
    /* Fall through to the default live type for unknown indices. */
    return RADIO_DEVICE_HACKRF;
#elif HAVE_BLADERF
    return RADIO_DEVICE_BLADERF;
#elif HAVE_BIRRIASDR
    return RADIO_DEVICE_BIRRIA;
#else
    return RADIO_DEVICE_FILE;
#endif
}

void backend_set_debug(int on)
{
    g_gui_debug = on ? 1 : 0;
}

/* Resolve the GUI gain selection into a session-ready radio_gain_spec_t.
 * NULL = device defaults (present == 0, session fills per-device values).
 * Non-NULL = explicit selection (present == 1), defensively clamped to the
 * hardware grid so QML ints can never fail a session start: HackRF LNA is
 * snapped down to an 8 dB step in 0..40, VGA is snapped down to an even
 * value in 0..62, AMP is normalized to 0/1, bladeRF gain is clamped to
 * 0..60 dB. Only the fields for the selected input type are read. */
static int clamp_int(int v, int lo, int hi)
{
    return v < lo ? lo : (v > hi ? hi : v);
}

static void backend_resolve_gain(int input_type, const backend_gain_t *gui,
                                 radio_gain_spec_t *out)
{
    radio_device_type_t dev = backend_device_for_input(input_type);
    radio_gain_default(out);
    if (!gui)
        return;
    out->present = 1;
    if (dev == RADIO_DEVICE_HACKRF)
    {
        int lna = gui->hackrf_lna;
        int vga = gui->hackrf_vga;
        if (lna < RADIO_HACKRF_LNA_MIN)
            lna = RADIO_HACKRF_LNA_MIN;
        if (lna > RADIO_HACKRF_LNA_MAX)
            lna = RADIO_HACKRF_LNA_MAX;
        lna = (lna / 8) * 8;
        if (vga < RADIO_HACKRF_VGA_MIN)
            vga = RADIO_HACKRF_VGA_MIN;
        if (vga > RADIO_HACKRF_VGA_MAX)
            vga = RADIO_HACKRF_VGA_MAX;
        vga = (vga / 2) * 2;
        out->hackrf_lna = lna;
        out->hackrf_vga = vga;
        out->hackrf_amp = gui->hackrf_amp ? 1 : 0;
    }
    else if (dev == RADIO_DEVICE_BLADERF)
    {
        int g = gui->bladerf_gain_db;
        if (g < RADIO_BLADERF_GAIN_MIN)
            g = RADIO_BLADERF_GAIN_MIN;
        if (g > RADIO_BLADERF_GAIN_MAX)
            g = RADIO_BLADERF_GAIN_MAX;
        out->bladerf_gain_db = g;
    }
    else if (dev == RADIO_DEVICE_BIRRIA)
    {
        out->birria_lna = clamp_int(gui->birria_lna, RADIO_BIRRIA_LNA_MIN,
                                    RADIO_BIRRIA_LNA_MAX);
        out->birria_lpf = clamp_int(gui->birria_lpf, RADIO_BIRRIA_LPF_MIN,
                                    RADIO_BIRRIA_LPF_MAX);
        out->birria_dig = clamp_int(gui->birria_dig, RADIO_BIRRIA_DIG_MIN,
                                    RADIO_BIRRIA_DIG_MAX);
    }
}

void backend_birria_default_gain(int *lna, int *lpf, int *dig)
{
    if (lna)
        *lna = RADIO_BIRRIA_LNA_DEFAULT;
    if (lpf)
        *lpf = RADIO_BIRRIA_LPF_DEFAULT;
    if (dig)
        *dig = RADIO_BIRRIA_DIG_DEFAULT;
}

int backend_input_owns_hci(int input_type, const char *device_id, int hci_dev)
{
    if (input_type == BACKEND_INPUT_FILE)
        return 0;
    return session_device_owns_hci(backend_device_for_input(input_type),
                                   device_id, hci_dev) ? 1 : 0;
}

void backend_last_radio_error(char *out, size_t out_len)
{
    radio_last_error(out, out_len);
}

/* Inverse of backend_device_for_input(): BACKEND_INPUT_* for a live radio
 * type, or -1 when the type is not a compiled-in live radio. */
static int backend_input_for_device(radio_device_type_t type)
{
    switch (type)
    {
#if HAVE_HACKRF
    case RADIO_DEVICE_HACKRF:
        return BACKEND_INPUT_HACKRF;
#endif
#if HAVE_BLADERF
    case RADIO_DEVICE_BLADERF:
        return BACKEND_INPUT_BLADERF;
#endif
#if HAVE_BIRRIASDR
    case RADIO_DEVICE_BIRRIA:
        return BACKEND_INPUT_BIRRIA;
#endif
    default:
        return -1;
    }
}

int backend_live_input_types(int *out_types, int max)
{
    int n = 0;

    if (!out_types || max <= 0)
        return 0;
    for (int t = 0; t < (int)RADIO_DEVICE_TYPE_COUNT && n < max; t++)
    {
        radio_device_type_t type = (radio_device_type_t)t;
        if (!radio_device_type_is_live(type) || !radio_device_type_name(type))
            continue;
        int input = backend_input_for_device(type);
        if (input < 0)
            continue;
        out_types[n++] = input;
    }
    return n;
}

int backend_input_type_label(int input_type, char *out, size_t out_len)
{
    const char *label = NULL;

    if (!out || out_len == 0u)
        return -1;
    switch (input_type)
    {
    case BACKEND_INPUT_HACKRF:
        label = "HackRF";
        break;
    case BACKEND_INPUT_BLADERF:
        label = "bladeRF";
        break;
    case BACKEND_INPUT_BIRRIA:
        label = "BirriaSDR";
        break;
    case BACKEND_INPUT_FILE:
        label = "File";
        break;
    default:
        return -1;
    }
    snprintf(out, out_len, "%s", label);
    return 0;
}

int backend_list_devices(int input_type, char ***out_identifiers,
                         size_t *out_count)
{
    if (!out_identifiers || !out_count)
        return -1;
    *out_identifiers = NULL;
    *out_count = 0u;
    if (input_type == BACKEND_INPUT_FILE)
        return 0;
    return radio_list_devices(backend_device_for_input(input_type),
                              out_identifiers, out_count);
}

void backend_free_device_list(char ***identifiers, size_t count)
{
    radio_free_device_list(identifiers, count);
}

unsigned int backend_default_bredr_count(int input_type)
{
    return session_default_bredr_count(backend_device_for_input(input_type));
}

unsigned int backend_default_ble_count(int input_type)
{
    return session_default_ble_count(backend_device_for_input(input_type));
}

int backend_supported_counts(int input_type, int le_grid,
                             unsigned *out, int max)
{
    if (!out || max <= 0)
        return 0;
    return (int)session_supported_counts(backend_device_for_input(input_type),
                                         le_grid ? SESSION_REF_BLE : SESSION_REF_BREDR,
                                         out, (size_t)max);
}

int backend_compute_tune(int le_grid, unsigned int bottom, unsigned int count,
                         uint32_t *lo_hz, uint32_t *rate_hz)
{
    return session_compute_tune(le_grid ? SESSION_REF_BLE : SESSION_REF_BREDR,
                                bottom, count, lo_hz, rate_hz) == SESSION_LAYOUT_OK
               ? 0 : -1;
}

unsigned int backend_le_channel_for_rf(unsigned int rf)
{
    return rf < BLE_RF_CHANNEL_COUNT ? ble_channel_number_for_rf((uint16_t)rf) : 0u;
}

/* ---------------------------------------------------------------------------
 * Local formatting helpers
 * ---------------------------------------------------------------------------*/

/* "AA:BB:CC:DD:EE:FF (Public|Random)", or "--" for no address. */
static void fmt_addr_field(char *out, size_t out_sz, const ble_address_t *addr)
{
    if (!addr)
    {
        snprintf(out, out_sz, "--");
        return;
    }
    char buf[BLE_ADDR_STR_LEN];
    ble_format_addr(buf, addr->addr);
    snprintf(out, out_sz, "%s%s", buf,
             addr->kind == BLE_ADDR_RANDOM ? " (Random)" : " (Public)");
}

/* "XX XX XX" of up to @p n bytes, truncated to fit @p cap. Returns the
 * number of bytes shown. */
static unsigned int fmt_hex(char *out, size_t cap, const uint8_t *data,
                            unsigned int n)
{
    size_t pos = 0u;
    unsigned int shown = 0u;
    out[0] = '\0';
    for (; shown < n && pos + 4u <= cap; shown++)
        pos += (size_t)snprintf(out + pos, cap - pos, shown ? " %02X" : "%02X",
                                data[shown]);
    return shown;
}

/* Receive time of an event in seconds, as "%.6f". */
static void fmt_event_time(char *out, size_t cap, const rx_metadata_t *m)
{
    double t = (m->radio_sample_rate_hz > 0u)
                   ? (double)m->radio_start_sample_index / (double)m->radio_sample_rate_hz
                   : 0.0;
    snprintf(out, cap, "%.6f", t);
}

/* Fill the row's source / destination columns and the source's address
 * subtype from an advertising PDU. */
static void set_src_dst(backend_row_t *row, const ble_adv_pdu_t *adv)
{
    const ble_address_t *src = NULL;
    const ble_address_t *dst = NULL;
    const char *dst_text = "--";

    switch (adv->pdu_type & BLE_ADV_HDR_TYPE_MASK)
    {
    case BLE_PDU_ADV_IND:
        src = &adv->payload.adv_ind.adv_addr;
        dst_text = "Broadcast";
        break;
    case BLE_PDU_ADV_NONCONN_IND:
        src = &adv->payload.adv_nonconn_ind.adv_addr;
        dst_text = "Broadcast";
        break;
    case BLE_PDU_ADV_SCAN_IND:
        src = &adv->payload.adv_scan_ind.adv_addr;
        dst_text = "Broadcast";
        break;
    case BLE_PDU_ADV_DIRECT_IND:
        src = &adv->payload.adv_direct_ind.adv_addr;
        dst = &adv->payload.adv_direct_ind.target_addr;
        break;
    case BLE_PDU_SCAN_REQ:
        src = &adv->payload.scan_req.scanner_addr;
        dst = &adv->payload.scan_req.adv_addr;
        break;
    case BLE_PDU_SCAN_RSP:
        src = &adv->payload.scan_rsp.adv_addr;
        break;
    case BLE_PDU_CONNECT_IND:
        src = &adv->payload.connect_ind.init_addr;
        dst = &adv->payload.connect_ind.adv_addr;
        break;
    case BLE_PDU_ADV_EXT_IND:
    case BLE_PDU_AUX_CONNECT_RSP:
        if (adv->payload.ext.flags & BLE_EXT_HDR_ADVA)
            src = &adv->payload.ext.adv_addr;
        if (adv->payload.ext.flags & BLE_EXT_HDR_TARGETA)
            dst = &adv->payload.ext.target_addr;
        else if (adv->pdu_type == BLE_PDU_ADV_EXT_IND)
            dst_text = "Broadcast";
        break;
    default:
        break;
    }

    if (src)
        ble_format_addr(row->src, src->addr);
    else
        snprintf(row->src, sizeof(row->src), "--");
    if (dst)
        ble_format_addr(row->dst, dst->addr);
    else
        snprintf(row->dst, sizeof(row->dst), "%s", dst_text);
    snprintf(row->addr_type, sizeof(row->addr_type), "%s", ble_addr_subtype_name(src));
}

static void add_detail(backend_row_t *row, const char *key, const char *fmt, ...)
{
    if (row->detail_count + row->detail_reserve >= BACKEND_DETAIL_MAX)
        return;
    unsigned int i = row->detail_count++;
    snprintf(row->detail_keys[i], BACKEND_DETAIL_KEY_LEN, "%s", key);
    snprintf(row->detail_sects[i], BACKEND_DETAIL_SECT_LEN, "%s", row->detail_cur_sect);

    va_list ap;
    va_start(ap, fmt);
    vsnprintf(row->detail_vals[i], BACKEND_DETAIL_VAL_LEN, fmt, ap);
    va_end(ap);
}

/* Start a Frame Info section: following add_detail() rows belong to it.
 * Every frame uses the same order: Capture, Access Code, Header,
 * Addresses, Payload, AD #n, FHS, Integrity, Piconet State. */
static void detail_section(backend_row_t *row, const char *fmt, ...)
{
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(row->detail_cur_sect, sizeof(row->detail_cur_sect), fmt, ap);
    va_end(ap);
}

/* Capture section, identical for every frame (row->no/time already set).
 * LE channel_index is the LE channel number; BR/EDR's is the RF channel. */
static void add_capture_details(backend_row_t *row, const rx_metadata_t *m,
                                receiver_phy_t phy, bool is_le)
{
    detail_section(row, "Capture");
    add_detail(row, "Frame", "%lu", row->no);
    add_detail(row, "Time", "%s", row->time);
    add_detail(row, "Channel", "%u", m->channel_index);
    unsigned int mhz = 0u;
    if (is_le)
    {
        unsigned int rf = ble_rf_for_channel_number(m->channel_index);
        if (rf < BLE_RF_CHANNEL_COUNT)
            mhz = ble_rf_channel_freq_hz(rf) / 1000000u;
    }
    else if (m->channel_index < 79u)
    {
        mhz = 2402u + m->channel_index;
    }
    if (mhz)
        add_detail(row, "Frequency", "%u MHz", mhz);
    else
        add_detail(row, "Frequency", "--");
    add_detail(row, "PHY", "%s", receiver_phy_name(phy));
    add_detail(row, "RSSI", "%.1f dBr", m->rssi_dbr);
}

static const char *ble_addr_kind_text(ble_addr_kind_t k)
{
    return k == BLE_ADDR_RANDOM ? "random" : "public";
}

/* One "AD #n · <type>" section: the raw TLV, then decoded fields. */
static void add_ad_details(backend_row_t *row, unsigned int n, const ble_ad_struct_t *ad)
{
    const uint8_t *d = ad->data;
    char hex[BACKEND_DETAIL_VAL_LEN];
    fmt_hex(hex, sizeof(hex), d, ad->len);
    detail_section(row, "AD #%u · %s", n, bt_assigned_ad_type_name(ad->type));
    add_detail(row, "Raw", "type=0x%02X len=%u data=%s", ad->type, ad->len + 1u, hex);

    /* Service UUID lists: resolve each UUID to its assigned name. */
    unsigned int width = ble_ad_uuid_list_width(ad->type);
    for (unsigned int j = 0; width && j + width <= ad->len; j += width)
    {
        if (width == 2u)
        {
            uint16_t uuid = bt_le16(d + j);
            const char *nm = bt_assigned_service_uuid_name(uuid);
            add_detail(row, "Service", "%s (0x%04X)", nm ? nm : "Unknown", uuid);
        }
        else if (width == 4u)
        {
            add_detail(row, "Service", "0x%08X", bt_le32(d + j));
        }
        else
        {
            char uuid_str[BT_UUID128_STR_LEN];
            bt_format_uuid128(d + j, uuid_str);
            add_detail(row, "Service", "%s", uuid_str);
        }
    }

    switch (ad->type)
    {
    case BLE_AD_FLAGS:
        if (ad->len >= 1u)
        {
            char flags[BACKEND_FLAGS_TEXT_LEN];
            ble_adv_flags_format(d[0], flags, sizeof(flags));
            add_detail(row, "Flags", "%s (0x%02X)", flags, d[0]);
        }
        break;
    case BLE_AD_TX_POWER:
        if (ad->len >= 1u)
            add_detail(row, "Tx Power", "%d dBm", (int)(int8_t)d[0]);
        break;
    case BLE_AD_APPEARANCE:
        if (ad->len >= 2u)
        {
            char app_str[BACKEND_APPEARANCE_TEXT_LEN];
            bt_assigned_appearance_format(bt_le16(d), app_str, sizeof(app_str));
            add_detail(row, "Appearance", "%s", app_str);
        }
        break;
    case BLE_AD_CLASS_OF_DEVICE:
        if (ad->len >= 3u)
        {
            uint32_t cod = bt_le24(d);
            char cod_str[BACKEND_COD_TEXT_LEN];
            bt_cod_format(cod, cod_str, sizeof(cod_str));
            add_detail(row, "Class of Device", "%s (0x%06X)", cod_str, cod);
        }
        break;
    case BLE_AD_SERVICE_DATA16:
        if (ad->len >= 2u)
        {
            uint16_t uuid = bt_le16(d);
            add_detail(row, "Service Data", "%s (0x%04X)",
                       bt_assigned_service_uuid_name(uuid), uuid);
        }
        break;
    case BLE_AD_SERVICE_DATA32:
        if (ad->len >= 4u)
            add_detail(row, "Service Data", "0x%08X", bt_le32(d));
        break;
    case BLE_AD_NAME_SHORT:
    case BLE_AD_NAME_COMPLETE:
    {
        /* The local name, verbatim (non-printable bytes shown as '.'). */
        char name[BACKEND_DETAIL_VAL_LEN];
        size_t nl = 0u;
        for (unsigned int j = 0; j < ad->len && nl + 1u < sizeof(name); j++)
            name[nl++] = (d[j] >= 0x20 && d[j] < 0x7f) ? (char)d[j] : '.';
        name[nl] = '\0';
        add_detail(row, "Device Name", "%s", name);
        break;
    }
    case BLE_AD_MANUFACTURER:
        /* Leading 16-bit SIG company identifier. */
        if (ad->len >= 2u)
        {
            uint16_t cid = bt_le16(d);
            add_detail(row, "Manufacturer", "%s (0x%04X)",
                       bt_assigned_company_name(cid), cid);
        }
        break;
    default:
        break;
    }
}

static void build_detail(backend_row_t *row, const ble_packet_t *pkt,
                         const rx_metadata_t *meta, const ble_frame_t *frame)
{
    const ble_adv_pdu_t *adv = &pkt->pdu.adv;
    const uint8_t t = (uint8_t)(adv->pdu_type & BLE_ADV_HDR_TYPE_MASK);
    char buf[64];

    add_capture_details(row, meta, frame->phy, true);

    detail_section(row, "Access Code");
    add_detail(row, "Access Address", "0x%08" PRIX32 " (advertising)",
               frame->access_address);

    detail_section(row, "Header");
    add_detail(row, "PDU Type", "%s (%s)",
               ble_pdu_type_name(adv->pdu_type), ble_pdu_type_desc(adv->pdu_type));
    add_detail(row, "TxAdd", "%u (%s)", (unsigned int)adv->tx_addr_kind,
               ble_addr_kind_text(adv->tx_addr_kind));
    add_detail(row, "RxAdd", "%u (%s)", (unsigned int)adv->rx_addr_kind,
               ble_addr_kind_text(adv->rx_addr_kind));
    add_detail(row, "Length", "%u", (unsigned int)adv->payload_len);

    /* Addresses by PDU type; only the ones that PDU carries. */
    detail_section(row, "Addresses");
    const char *len_key = "AdvData Length";
    int data_len = -1;
    switch (t)
    {
    case BLE_PDU_ADV_IND:
        fmt_addr_field(buf, sizeof(buf), &adv->payload.adv_ind.adv_addr);
        add_detail(row, "AdvA", "%s", buf);
        data_len = adv->payload.adv_ind.adv_data_len;
        break;
    case BLE_PDU_ADV_DIRECT_IND:
        fmt_addr_field(buf, sizeof(buf), &adv->payload.adv_direct_ind.adv_addr);
        add_detail(row, "AdvA", "%s", buf);
        fmt_addr_field(buf, sizeof(buf), &adv->payload.adv_direct_ind.target_addr);
        add_detail(row, "TargetA", "%s", buf);
        data_len = 0;
        break;
    case BLE_PDU_ADV_NONCONN_IND:
        fmt_addr_field(buf, sizeof(buf), &adv->payload.adv_nonconn_ind.adv_addr);
        add_detail(row, "AdvA", "%s", buf);
        data_len = adv->payload.adv_nonconn_ind.adv_data_len;
        break;
    case BLE_PDU_SCAN_REQ:
        fmt_addr_field(buf, sizeof(buf), &adv->payload.scan_req.adv_addr);
        add_detail(row, "AdvA", "%s", buf);
        fmt_addr_field(buf, sizeof(buf), &adv->payload.scan_req.scanner_addr);
        add_detail(row, "ScanA", "%s", buf);
        data_len = 0;
        break;
    case BLE_PDU_SCAN_RSP:
        fmt_addr_field(buf, sizeof(buf), &adv->payload.scan_rsp.adv_addr);
        add_detail(row, "AdvA", "%s", buf);
        data_len = adv->payload.scan_rsp.adv_data_len;
        break;
    case BLE_PDU_CONNECT_IND:
        fmt_addr_field(buf, sizeof(buf), &adv->payload.connect_ind.adv_addr);
        add_detail(row, "AdvA", "%s", buf);
        fmt_addr_field(buf, sizeof(buf), &adv->payload.connect_ind.init_addr);
        add_detail(row, "InitA", "%s", buf);
        len_key = "LLData Length";
        data_len = adv->payload.connect_ind.ll_data_len;
        break;
    case BLE_PDU_ADV_SCAN_IND:
        fmt_addr_field(buf, sizeof(buf), &adv->payload.adv_scan_ind.adv_addr);
        add_detail(row, "AdvA", "%s", buf);
        data_len = adv->payload.adv_scan_ind.adv_data_len;
        break;
    case BLE_PDU_ADV_EXT_IND:
    case BLE_PDU_AUX_CONNECT_RSP:
    {
        const ble_adv_ext_t *e = &adv->payload.ext;
        static const char *modes[] = {"Non-connectable", "Connectable",
                                      "Scannable", "Reserved"};
        static const char *phys[] = {"LE 1M", "LE 2M", "LE Coded", "Reserved"};
        if (e->flags & BLE_EXT_HDR_ADVA)
        {
            fmt_addr_field(buf, sizeof(buf), &e->adv_addr);
            add_detail(row, "AdvA", "%s", buf);
        }
        else
            add_detail(row, "AdvA", "(in aux packet)");
        if (e->flags & BLE_EXT_HDR_TARGETA)
        {
            fmt_addr_field(buf, sizeof(buf), &e->target_addr);
            add_detail(row, "TargetA", "%s", buf);
        }
        detail_section(row, "Extended Header");
        add_detail(row, "AdvMode", "%s", modes[e->adv_mode & 3u]);
        if (e->flags & BLE_EXT_HDR_ADI)
            add_detail(row, "ADI", "SID %u, DID 0x%03X", e->adi_sid, e->adi_did);
        if (e->flags & BLE_EXT_HDR_AUXPTR)
            add_detail(row, "AuxPtr", "ch %u, %s, +%u us", e->aux_channel,
                       e->aux_phy < 3u ? phys[e->aux_phy] : phys[3],
                       e->aux_offset_us);
        if (e->flags & BLE_EXT_HDR_TXPOWER)
            add_detail(row, "TxPower", "%d dBm", e->tx_power);
        data_len = e->adv_data_len;
        break;
    }
    default:
        add_detail(row, "AdvA", "--");
        break;
    }

    detail_section(row, "Payload");
    if (data_len >= 0)
        add_detail(row, len_key, "%d", data_len);
    else
        add_detail(row, "Payload", "(reserved/unknown PDU type)");

    /* AdvData TLV breakdown, one section per AD structure; one slot is
     * held back so the Integrity section always fits. */
    unsigned int ad_len = 0u;
    const uint8_t *ad_data = ble_adv_data_bytes(adv, &ad_len);
    unsigned int pos = 0u;
    unsigned int n = 0u;
    ble_ad_struct_t ad;
    row->detail_reserve = 1u;
    while (row->detail_count + row->detail_reserve < BACKEND_DETAIL_MAX &&
           ble_ad_next(ad_data, ad_len, &pos, &ad))
        add_ad_details(row, ++n, &ad);
    row->detail_reserve = 0u;

    detail_section(row, "Integrity");
    add_detail(row, "CRC", "0x%06" PRIX32 " (%s)", pkt->crc,
               ble_verify_crc(pkt) ? "PASS" : "FAIL");
}

static void build_data_detail(backend_row_t *row, const ble_packet_t *pkt,
                              const rx_metadata_t *meta)
{
    const ble_data_pdu_t *data = &pkt->pdu.data;

    add_capture_details(row, meta, pkt->phy, true);

    detail_section(row, "Access Code");
    add_detail(row, "Access Address", "0x%08" PRIX32, pkt->access_address);
    add_detail(row, "CRC Init", "0x%06" PRIX32, pkt->crc_init);

    detail_section(row, "Header");
    add_detail(row, "LLID", "%u (%s)", (unsigned int)data->llid,
               ble_llid_name(data->llid));
    add_detail(row, "NESN", "%u", (unsigned int)data->nesn);
    add_detail(row, "SN", "%u", (unsigned int)data->sn);
    add_detail(row, "MD", "%u", (unsigned int)data->md);
    add_detail(row, "Length", "%u", (unsigned int)data->payload_len);

    /* Payload hex, capped so it stays inside the detail value buffer. */
    detail_section(row, "Payload");
    if (data->payload_len == 0u)
    {
        add_detail(row, "Payload", "(empty)");
    }
    else
    {
        /* Leave room for the "... (+N bytes)" suffix. */
        char hex[BACKEND_DETAIL_VAL_LEN - 24u];
        unsigned int show = fmt_hex(hex, sizeof(hex), data->payload,
                                    data->payload_len);
        if (show < data->payload_len)
            add_detail(row, "Payload", "%s ... (+%u bytes)", hex,
                       (unsigned int)(data->payload_len - show));
        else
            add_detail(row, "Payload", "%s", hex);
    }

    detail_section(row, "Integrity");
    add_detail(row, "CRC", "0x%06" PRIX32 " (%s)", pkt->crc,
               ble_verify_crc(pkt) ? "PASS" : "FAIL");
}

static void build_raw(backend_row_t *row, const ble_frame_t *frame)
{
    unsigned int pos = 0u;
    row->raw[pos++] = frame->preamble;
    for (unsigned int i = 0u; i < 4u; i++)
        row->raw[pos++] = (uint8_t)(frame->access_address >> (8u * i));
    for (unsigned int i = 0u; i < frame->raw_pdu_bytes && pos < BACKEND_RAW_MAX_BYTES; i++)
        row->raw[pos++] = frame->raw_pdu[i];
    row->raw_len = pos;
}

/* ---------------------------------------------------------------------------
 * BLE packet trampoline (runs on the session worker thread)
 * ---------------------------------------------------------------------------*/

static void ble_packet_trampoline(const ble_event_t *event, void *user)
{
    backend_session_t *bs = (backend_session_t *)user;
    if (!bs || !event || !bs->on_row)
        return;

    ble_packet_t pkt;
    if (ble_decode_frame(&event->frame, event->meta.channel_index, &pkt) != 0)
    {
        /* When CRC enforcement is on, drop decode failures silently — the
         * receiver effectively goes back to searching and emits nothing.
         * Otherwise surface a minimal "DECODE_FAIL" row so the capture is
         * still visible in the UI. */
        if (bs->enforce_crc)
            return;

        backend_row_t row;
        memset(&row, 0, sizeof(row));
        row.no = ++bs->packet_count;
        const rx_metadata_t *m = &event->meta;
        fmt_event_time(row.time, sizeof(row.time), m);
        row.rssi_db = m->rssi_dbr;
        snprintf(row.proto, sizeof(row.proto), "LE");
        row.ch_idx = m->channel_index;
        snprintf(row.addr, sizeof(row.addr), "0x%08" PRIX32, event->frame.access_address);
        snprintf(row.src, sizeof(row.src), "--");
        snprintf(row.dst, sizeof(row.dst), "--");
        snprintf(row.type, sizeof(row.type), "DECODE_FAIL");
        snprintf(row.info, sizeof(row.info), "CRC %s", "FAIL");
        build_raw(&row, &event->frame);
        add_capture_details(&row, m, event->frame.phy, true);
        detail_section(&row, "Access Code");
        add_detail(&row, "Access Address", "0x%08" PRIX32, event->frame.access_address);
        detail_section(&row, "Integrity");
        add_detail(&row, "Decode", "FAILED");
        bs->on_row(&row, bs->user);
        return;
    }

    /* CRC enforcement: drop frames that decoded but failed CRC verification. */
    if (bs->enforce_crc && !ble_verify_crc(&pkt))
        return;

    backend_row_t row;
    memset(&row, 0, sizeof(row));
    row.no = ++bs->packet_count;

    const rx_metadata_t *m = &event->meta;
    fmt_event_time(row.time, sizeof(row.time), m);
    row.rssi_db = m->rssi_dbr;
    snprintf(row.proto, sizeof(row.proto), "LE");
    row.ch_idx = m->channel_index;
    snprintf(row.addr, sizeof(row.addr), "0x%08" PRIX32, event->frame.access_address);

    /* Data-channel (LL) PDUs carry no device addresses: the connection is
     * identified by its random access address. The registry only surfaces
     * these once the per-connection CRCInit is confirmed, so every row below
     * is a recovered link-layer connection. */
    if (!pkt.is_adv_pdu)
    {
        const ble_data_pdu_t *data = &pkt.pdu.data;
        snprintf(row.type, sizeof(row.type), "LL_DATA");
        snprintf(row.info, sizeof(row.info),
                 "llid=%s sn=%u nesn=%u md=%u len=%u crc=%s",
                 ble_llid_name(data->llid),
                 (unsigned int)data->sn,
                 (unsigned int)data->nesn,
                 (unsigned int)data->md,
                 (unsigned int)data->payload_len,
                 ble_verify_crc(&pkt) ? "PASS" : "FAIL");
        snprintf(row.src, sizeof(row.src), "--");
        snprintf(row.dst, sizeof(row.dst), "--");
        build_data_detail(&row, &pkt, m);
        build_raw(&row, &event->frame);
        bs->on_row(&row, bs->user);
        return;
    }

    snprintf(row.type, sizeof(row.type), "%s", ble_pdu_type_name(pkt.pdu.adv.pdu_type));
    snprintf(row.info, sizeof(row.info), "%s, CRC %s",
             ble_pdu_type_desc(pkt.pdu.adv.pdu_type),
             ble_verify_crc(&pkt) ? "PASS" : "FAIL");

    set_src_dst(&row, &pkt.pdu.adv);
    build_detail(&row, &pkt, m, &event->frame);
    build_raw(&row, &event->frame);

    bs->on_row(&row, bs->user);
}

/* ---------------------------------------------------------------------------
 * BR/EDR packet trampoline (runs on the session worker thread)
 * ---------------------------------------------------------------------------*/

/* Raw on-air bytes: the 54-bit FEC header (packed LSB-first) followed by the
 * on-air payload bytes. Not dewhitened. */
static void bredr_build_raw(backend_row_t *row, const bredr_frame_t *frame)
{
    unsigned int pos = 0u;
    if (frame->has_header)
    {
        uint64_t h = frame->header_raw & BREDR_HEADER_FEC_MASK;
        for (unsigned int i = 0u; i < (BREDR_HEADER_FEC_BITS + 7u) / 8u; i++)
            row->raw[pos++] = (uint8_t)(h >> (8u * i));
    }
    unsigned int n = bredr_frame_air_payload_bytes(frame);
    for (unsigned int i = 0u; i < n && pos < BACKEND_RAW_MAX_BYTES; i++)
        row->raw[pos++] = frame->air_payload[i];
    row->raw_len = pos;
}

static void bredr_packet_trampoline(const bredr_event_t *event,
                                    const bredr_connection_snapshot_t *connection,
                                    void *user)
{
    backend_session_t *bs = (backend_session_t *)user;
    if (!bs || !event || !bs->on_row)
        return;

    const bredr_frame_t *frame = &event->frame;
    const rx_metadata_t *m = &event->meta;

    backend_row_t row;
    memset(&row, 0, sizeof(row));
    row.no = ++bs->packet_count;

    fmt_event_time(row.time, sizeof(row.time), m);
    row.rssi_db = m->rssi_dbr;
    snprintf(row.proto, sizeof(row.proto), "BR/EDR");
    row.ch_idx = m->channel_index;

    uint32_t lap = frame->lap & BREDR_LAP_MASK;

    /* Address: full UAP+LAP (UAP shown as "??" until recovered). */
    bredr_format_bdaddr(row.addr, sizeof(row.addr), lap,
                        connection ? connection->uap : 0u,
                        connection && connection->uap_valid);

    /* src/dst/type stay "--" until the header can be dewhitened. */
    snprintf(row.src, sizeof(row.src), "--");
    snprintf(row.dst, sizeof(row.dst), "--");
    snprintf(row.type, sizeof(row.type), "--");

    bredr_packet_t pkt;
    int decoded = bredr_decode_with_connection(frame, connection, m, &pkt) == 0;
    if (decoded)
    {
        snprintf(row.type, sizeof(row.type), "%s",
                 bredr_packet_type_name_phy(pkt.header.type, pkt.phy));
        bredr_format_direction(&pkt.header, connection->central_clk_1_6,
                               row.src, sizeof(row.src),
                               row.dst, sizeof(row.dst));
    }
    if (bredr_lap_is_inquiry(lap))
        snprintf(row.type, sizeof(row.type), "INQUIRY");

    /* Info summary line. */
    char uap_str[8];
    char clk_str[8];
    if (connection && connection->uap_valid)
        snprintf(uap_str, sizeof(uap_str), "%02X", connection->uap);
    else
        snprintf(uap_str, sizeof(uap_str), "??");
    if (connection && connection->clk_known)
        snprintf(clk_str, sizeof(clk_str), "%02u", connection->central_clk_1_6);
    else
        snprintf(clk_str, sizeof(clk_str), "??");
    snprintf(row.info, sizeof(row.info), "ac=%u uap=%s clk=%s track=%d",
             frame->ac_errors, uap_str, clk_str,
             connection ? connection->tracking_state : -1);

    bredr_build_raw(&row, frame);

    /* FHS payload (inquiry/page responses, role switches): CRC- and
     * parity-gated, so a mis-decode never yields an address. Inquiry
     * responses are seeded with the DCI (UAP 0x00) at an unknown clock. */
    bredr_fhs_t fhs;
    bool have_fhs = false;
    if (frame->has_header && frame->air_payload_bits >= 240u)
    {
        if (decoded && pkt.header.type == BREDR_PT_FHS && connection->uap_valid)
            have_fhs = bredr_fhs_extract(frame, connection->uap,
                                         connection->clk_known
                                             ? (int)connection->central_clk_1_6 : -1,
                                         &fhs) == 0;
        else if (bredr_lap_is_inquiry(lap))
            have_fhs = bredr_fhs_extract(frame, 0x00u, -1, &fhs) == 0;
    }
    if (have_fhs)
        snprintf(row.type, sizeof(row.type), "FHS");

    /* Frame Info sections (same order as LE; see detail_section()). */
    /* The decoded header refines the signal's verdict (EDR rate from TYPE). */
    add_capture_details(&row, m, decoded ? pkt.phy : frame->phy, false);

    detail_section(&row, "Access Code");
    add_detail(&row, "LAP", "0x%06" PRIX32 "%s", lap,
               bredr_lap_is_inquiry(lap) ? " (inquiry)" : "");
    if (connection && connection->uap_valid)
        add_detail(&row, "UAP", "0x%02X", connection->uap);
    else
        add_detail(&row, "UAP", "??");
    add_detail(&row, "AC Errors", "%u", frame->ac_errors);

    detail_section(&row, "Header");
    if (frame->has_header)
    {
        add_detail(&row, "Header (FEC)", "0x%014" PRIX64,
                   frame->header_raw & BREDR_HEADER_FEC_MASK);
        if (decoded)
        {
            add_detail(&row, "Type", "%u (%s)", pkt.header.type,
                       bredr_packet_type_name_phy(pkt.header.type, pkt.phy));
            add_detail(&row, "LT_ADDR", "%u", pkt.header.lt_addr & 0x07u);
            add_detail(&row, "FLOW", "%u", pkt.header.flow & 1u);
            add_detail(&row, "ARQN", "%u", pkt.header.arqn & 1u);
            add_detail(&row, "SEQN", "%u", pkt.header.seqn & 1u);
        }
        else
        {
            add_detail(&row, "Type", have_fhs ? "2 (FHS)" : "--");
            add_detail(&row, "LT_ADDR", "--");
            add_detail(&row, "FLOW", "--");
            add_detail(&row, "ARQN", "--");
            add_detail(&row, "SEQN", "--");
        }
    }
    else
    {
        add_detail(&row, "Header", "none (shortened access code)");
    }

    unsigned int pl_bytes = bredr_frame_air_payload_bytes(frame);
    if (frame->has_header || pl_bytes > 0u)
    {
        detail_section(&row, "Payload");
        if (decoded)
            add_detail(&row, "Payload Family", "%s", bredr_payload_family_name(pkt.family));
        else
            add_detail(&row, "Payload Family", have_fhs ? "FHS" : "--");
        /* Everything captured after the header, not the packet's payload
         * length (that needs decoding; NULL/POLL carry none at all). */
        add_detail(&row, "Captured Bytes", "%u (on air, after header)", pl_bytes);
        if (pl_bytes > 0u)
        {
            char hex[BACKEND_DETAIL_VAL_LEN];
            fmt_hex(hex, sizeof(hex), frame->air_payload, pl_bytes < 16u ? pl_bytes : 16u);
            add_detail(&row, "Payload Preview", "%s%s", hex, pl_bytes > 16u ? " ..." : "");
        }
        else
        {
            add_detail(&row, "Payload Preview", "--");
        }
        if (frame->has_header && !decoded && !have_fhs)
        {
            if (pkt.limit != BREDR_DECODE_LIMIT_NONE &&
                pkt.limit != BREDR_DECODE_LIMIT_IMPOSSIBLE_ACL_LENGTH)
                add_detail(&row, "Decode", "%s", bredr_decode_limit_desc(pkt.limit));
            else
                add_detail(&row, "Decode", "raw packet only");
        }
        else if (decoded && pkt.limit == BREDR_DECODE_LIMIT_EDR_PAYLOAD)
        {
            add_detail(&row, "Decode", "%s", bredr_decode_limit_desc(pkt.limit));
        }
    }

    if (have_fhs)
    {
        detail_section(&row, "FHS");
        add_detail(&row, "BD_ADDR", "%02X:%02X:%02X:%02X:%02X:%02X",
                   (unsigned)(fhs.nap >> 8), (unsigned)(fhs.nap & 0xFFu), fhs.uap,
                   (unsigned)((fhs.lap >> 16) & 0xFFu), (unsigned)((fhs.lap >> 8) & 0xFFu),
                   (unsigned)(fhs.lap & 0xFFu));
        uint64_t a = ((uint64_t)fhs.nap << 32) | ((uint64_t)fhs.uap << 24) |
                     (fhs.lap & 0xFFFFFFu);
        const char *vendor = bt_oui_lookup(a);
        add_detail(&row, "OUI", "%s",
                   vendor ? vendor : bt_oui_available() ? "Unregistered" : "No OUI database");
        char cod_str[BACKEND_COD_TEXT_LEN];
        bt_cod_format(fhs.cod, cod_str, sizeof(cod_str));
        add_detail(&row, "Class of Device", "%s (0x%06" PRIX32 ")", cod_str, fhs.cod);
        add_detail(&row, "LT_ADDR", "%u", fhs.lt_addr & 0x07u);
        add_detail(&row, "CLK27-2", "0x%07" PRIX32, fhs.clk27_2);
    }

    detail_section(&row, "Integrity");
    if (decoded)
        add_detail(&row, "HEC", "0x%02X (%s)", pkt.header.hec,
                   pkt.header.hec_ok ? "PASS" : "FAIL");
    else if (have_fhs)
        add_detail(&row, "HEC", "PASS (FHS CRC and parity verified)");
    else
        add_detail(&row, "HEC", "--");

    if (connection)
    {
        detail_section(&row, "Piconet State");
        if (connection->tracking_state < 0)
            add_detail(&row, "Tracking", "never locked");
        else if (connection->tracking_state == 0)
            add_detail(&row, "Tracking", "lock lost, reacquiring");
        else
            add_detail(&row, "Tracking", "locked, confidence %d/%d",
                       connection->tracking_state, BREDR_TRACKING_MAX);
        if (connection->clk_known)
            add_detail(&row, "CLK1-6", "%u", connection->central_clk_1_6);
        else
            add_detail(&row, "CLK1-6", "??");
        char clk[16];
        bredr_format_clock(connection, clk, sizeof(clk));
        add_detail(&row, "CLK", "%s", clk);
        if (connection->clk27_valid)
            add_detail(&row, "AFH Channels", "%d used, %d unused",
                       connection->afh_used, connection->afh_unused);
        else
            add_detail(&row, "AFH Channels", "--");
        add_detail(&row, "Connection Packets", "%lu", connection->total_packets);
        char mix[BACKEND_PHY_TEXT_LEN];
        bredr_format_phy_mix(connection, mix, sizeof(mix));
        add_detail(&row, "Connection PHYs", "%s", mix);
    }

    bs->on_row(&row, bs->user);
}

/* Active info columns of a BR/EDR connection row. */
/* List the non-zero packet-type counters (BR/EDR snapshot type_counts). */
static void backend_fill_pkt_types(backend_entity_t *e, const uint32_t counts[2][32],
                                   bool esco_lt)
{
    e->pkt_type_count = 0u;
    for (unsigned int k = 0; k < 32u && e->pkt_type_count < BACKEND_PKT_TYPE_MAX; k++)
    {
        if (!counts[0][k] && !counts[1][k])
            continue;
        backend_pkt_type_t *t = &e->pkt_types[e->pkt_type_count++];
        snprintf(t->name, sizeof(t->name), "%s", bredr_packet_key_name(k, esco_lt));
        t->from_central = counts[0][k];
        t->to_central = counts[1][k];
    }
}

static void backend_fill_active_info(backend_entity_t *e, const bredr_remote_info_t *ri)
{
    static const char *const states[] = {"", "pending", "querying", "complete",
                                         "gave up"};
    e->active_state = ri->state;
    if (ri->state == BREDR_REMOTE_INFO_NONE)
        return;
    const char *st = (ri->state >= 0 && ri->state <= BREDR_REMOTE_INFO_GAVE_UP)
                         ? states[ri->state] : "?";
    if (ri->state == BREDR_REMOTE_INFO_PENDING && ri->attempts > 0u)
        st = "retrying";
    /* Identity done, only the NAP left: say what it is doing. */
    char napst[64];
    if (ri->nap_wanted && (ri->have & BREDR_REMOTE_HAVE_FEATURES) &&
        ri->state != BREDR_REMOTE_INFO_COMPLETE)
    {
        snprintf(napst, sizeof(napst), "finding NAP via role switch (%u switch%s)",
                 ri->role_switches, ri->role_switches == 1u ? "" : "es");
        st = napst;
    }
    if (ri->state != BREDR_REMOTE_INFO_COMPLETE && ri->last_error[0])
        snprintf(e->active_status, sizeof(e->active_status), "%s, %u attempt%s (%s)",
                 st, ri->attempts, ri->attempts == 1u ? "" : "s", ri->last_error);
    else
        snprintf(e->active_status, sizeof(e->active_status), "%s, %u attempt%s", st,
                 ri->attempts, ri->attempts == 1u ? "" : "s");
    if (ri->have & BREDR_REMOTE_HAVE_NAME)
        snprintf(e->name, sizeof(e->name), "%s", ri->name); /* untruncated */
    if (ri->have & BREDR_REMOTE_HAVE_VERSION)
    {
        snprintf(e->lmp_version, sizeof(e->lmp_version), "%s (0x%x), subversion 0x%x",
                 bt_lmp_version_name(ri->lmp_version), ri->lmp_version,
                 ri->lmp_subversion);
        snprintf(e->manufacturer, sizeof(e->manufacturer), "%s (%u)",
                 bt_assigned_company_name(ri->manufacturer), ri->manufacturer);
    }
    memcpy(e->lmp_features, ri->features, sizeof(e->lmp_features));
    e->lmp_pages_valid = ri->pages_valid;
}

/* ---------------------------------------------------------------------------
 * Public API
 * ---------------------------------------------------------------------------*/

backend_session_t *backend_session_create(void)
{
    backend_session_t *bs = (backend_session_t *)calloc(1, sizeof(*bs));
    if (!bs)
        return NULL;
    bs->session = (session_t *)calloc(1, sizeof(*bs->session));
    if (!bs->session)
    {
        free(bs);
        return NULL;
    }
    bs->full_clock_solving = 1;
    return bs;
}

void backend_session_set_full_clock_solving(backend_session_t *session, int on)
{
    if (session)
        session->full_clock_solving = on ? 1 : 0;
}

_Static_assert(BACKEND_LE_PHY_1M == LE_PHY_MASK_1M &&
                   BACKEND_LE_PHY_2M == LE_PHY_MASK_2M &&
                   BACKEND_LE_PHY_CODED == LE_PHY_MASK_CODED,
               "backend LE PHY mask mirrors LE_PHY_MASK_*");

void backend_session_set_le_phys(backend_session_t *session, unsigned int mask)
{
    if (session)
        session->le_phys = mask & LE_PHY_MASK_ALL;
}

void backend_session_set_active_info(backend_session_t *session, int probe_names,
                                     int probe_extended, int probe_discoverable,
                                     int page_discoverable,
                                     int discover_interval_s, int hci_dev,
                                     const char *hci_addr)
{
    if (!session)
        return;
    session->probes = (probe_names ? SESSION_PROBE_NAMES : 0u) |
                      (probe_extended ? SESSION_PROBE_EXTENDED : 0u) |
                      (probe_discoverable ? SESSION_PROBE_DISCOVERABLE : 0u) |
                      (page_discoverable ? SESSION_PROBE_DISCOVERABLE_PAGE : 0u);
    session->discover_interval_s =
        discover_interval_s > 0 ? (unsigned int)discover_interval_s : 0u;
    session->hci_dev = hci_dev < 0 ? 0 : hci_dev;
    snprintf(session->hci_addr, sizeof(session->hci_addr), "%s", hci_addr ? hci_addr : "");
}

/* "AA:BB:CC:DD:EE:FF" -> the adapter's current index, or -1. */
static int backend_hci_dev_for_addr(const char *s)
{
    unsigned int v[6];
    if (!s || sscanf(s, "%2x:%2x:%2x:%2x:%2x:%2x", &v[0], &v[1], &v[2], &v[3], &v[4],
                     &v[5]) != 6)
        return -1;
    hci_bdaddr_t a;
    for (int i = 0; i < 6; i++)
        a.b[5 - i] = (uint8_t)v[i]; /* printed MSB first, stored LSB first */
    return hci_find_adapter(&a);
}

void backend_session_set_started_cb(backend_session_t *session,
                                    backend_started_fn fn, void *user)
{
    if (!session)
        return;
    session->started_cb = fn;
    session->started_user = user;
}

void backend_session_set_status_cb(backend_session_t *session,
                                   backend_status_fn fn, void *user)
{
    if (!session)
        return;
    session->status_cb = fn;
    session->status_user = user;
}

/* Open the active-info adapter for a BR/EDR / hybrid run (if enabled) and
 * report the outcome. */
static void backend_enable_active_info(backend_session_t *bs)
{
    if (!bs->probes)
        return;
    char msg[640];
    /* Index from the address at start: a USB adapter reset by the kernel
     * (or replugged) re-registers under a new hciN. */
    int dev = backend_hci_dev_for_addr(bs->hci_addr);
    if (dev >= 0)
        bs->hci_dev = dev;
    session_set_bredr_discover_interval(bs->session, bs->discover_interval_s);
    int rc = session_enable_bredr_active_info(bs->session, bs->hci_dev, bs->probes,
                                              msg, sizeof(msg));
    if (bs->status_cb)
        bs->status_cb(rc == 0 ? 1 : rc > 0 ? 2 : 0, msg, bs->status_user);
}

size_t backend_list_hci_adapters(backend_hci_adapter_t *out, size_t max)
{
    hci_adapter_t ads[HCI_MAX_ADAPTERS];
    int n = hci_list_adapters(ads, HCI_MAX_ADAPTERS);
    size_t k = 0u;
    for (int i = 0; i < n && out && k < max; i++, k++)
    {
        memset(&out[k], 0, sizeof(out[k]));
        out[k].dev_id = ads[i].dev_id;
        snprintf(out[k].name, sizeof(out[k].name), "hci%d", ads[i].dev_id);
        hci_bdaddr_format(&ads[i].bdaddr, out[k].addr, sizeof(out[k].addr));
        out[k].up = ads[i].up;
    }
    return k;
}

size_t backend_lmp_features_text(int page, const uint8_t bytes[8], char *out,
                                 size_t cap)
{
    if (page < 0)
        return 0u;
    return bt_lmp_features_format((unsigned int)page, bytes, out, cap);
}

void backend_session_set_ac_errors(backend_session_t *session,
                                   unsigned int max_ac_errors)
{
    if (session)
        session->max_ac_errors = (uint8_t)(max_ac_errors > 255u ? 255u : max_ac_errors);
}

void backend_session_destroy(backend_session_t *session)
{
    if (!session)
        return;
    if (session->session)
        session_destroy(session->session);
    free(session->session);
    free(session);
}

/* Reset per-run state and initialise the core session for @p input_type.
 * Returns 0 on success, -1 on failure. */
static int backend_session_begin(backend_session_t *bs, int input_type,
                                 const char *device_id, int enforce_crc,
                                 const backend_gain_t *gain,
                                 backend_row_fn on_row, void *user)
{
    if (!bs || !bs->session)
        return -1;
    bs->on_row = on_row;
    bs->user = user;
    bs->packet_count = 0ul;
    bs->enforce_crc = enforce_crc ? 1 : 0;

    session_config_t cfg = {
        .device_type = backend_device_for_input(input_type),
        .device_id = device_id,
        .debug = g_gui_debug,
    };
    backend_resolve_gain(input_type, gain, &cfg.gain);
    if (session_init(bs->session, &cfg) != 0)
        return -1;
    /* session_init() clears the session: set the started hook after it. */
    session_set_started_cb(bs->session, bs->started_cb, bs->started_user);
    return 0;
}

/* Tune and run until stopped. */
static int backend_session_tune_and_run(backend_session_t *bs,
                                        session_protocol_ref_t ref,
                                        unsigned int bottom, unsigned int count)
{
    if (session_tune(bs->session, ref, bottom, count) != 0)
        return -1;
    return session_run(bs->session);
}

/* Clamp a BR/EDR window to a supported (even, lane-split) count inside the
 * 79-channel band. */
static void clamp_bredr_window(unsigned int *count, unsigned int *bottom)
{
    /* BR/EDR windows are even counts, plus 79 ("all"): the full 0..78
     * band at 80 Msps -- never force it even (79 & ~1 == 78 snaps to 72). */
    unsigned int c = *count;
    if (c != BREDR_SESSION_MAX_CHANNELS)
        c &= ~1u;
    if (c < 2u)
        c = 2u;
    if (c > BREDR_SESSION_MAX_CHANNELS)
        c = BREDR_SESSION_MAX_CHANNELS;
    c = session_snap_bredr_count(c);
    if (c < 2u)
        c = 2u;
    unsigned int max_bottom = BREDR_SESSION_MAX_CHANNELS - c;
    if (*bottom > max_bottom)
        *bottom = max_bottom;
    *count = c;
}

int backend_session_run_ble(backend_session_t *session,
                            unsigned int bottom_le_rf,
                            unsigned int le_channel_count,
                            int input_type,
                            const char *device_id,
                            int enforce_crc,
                            const backend_gain_t *gain,
                            backend_row_fn on_row,
                            void *user)
{
    if (backend_session_begin(session, input_type, device_id, enforce_crc,
                              gain, on_row, user) != 0)
        return -1;

    /* Keep the LE window inside the 40 RF channels. */
    if (le_channel_count < 1u)
        le_channel_count = 1u;
    if (le_channel_count > BLE_SESSION_MAX_CHANNELS)
        le_channel_count = BLE_SESSION_MAX_CHANNELS;
    if (bottom_le_rf >= BLE_RF_CHANNEL_COUNT)
        bottom_le_rf = BLE_RF_CHANNEL_COUNT - 1u;
    if (bottom_le_rf + le_channel_count > BLE_RF_CHANNEL_COUNT)
        le_channel_count = BLE_RF_CHANNEL_COUNT - bottom_le_rf;

    session_ble_config_t ble_cfg = { .enforce_crc = session->enforce_crc,
                                     .phys = session->le_phys };
    session_enable_ble(session->session, &ble_cfg, ble_packet_trampoline, session);
    return backend_session_tune_and_run(session, SESSION_REF_BLE, bottom_le_rf,
                                        le_channel_count);
}

int backend_session_run_bredr(backend_session_t *session,
                              unsigned int channel_count,
                              unsigned int bottom_channel,
                              int input_type,
                              const char *device_id,
                              const backend_gain_t *gain,
                              backend_row_fn on_row,
                              void *user)
{
    if (backend_session_begin(session, input_type, device_id, 0, gain,
                              on_row, user) != 0)
        return -1;
    clamp_bredr_window(&channel_count, &bottom_channel);

    session_bredr_config_t bredr_cfg = { .max_ac_errors = session->max_ac_errors };
    session_enable_bredr(session->session, &bredr_cfg, bredr_packet_trampoline, session);
    session_set_bredr_full_clock_solving(session->session, session->full_clock_solving != 0);
    backend_enable_active_info(session);
    return backend_session_tune_and_run(session, SESSION_REF_BREDR, bottom_channel,
                                        channel_count);
}

int backend_session_run_hybrid(backend_session_t *session,
                               unsigned int channel_count,
                               unsigned int bottom_channel,
                               int enable_ble,
                               int input_type,
                               const char *device_id,
                               int enforce_crc,
                               const backend_gain_t *gain,
                               backend_row_fn on_row,
                               void *user)
{
    if (backend_session_begin(session, input_type, device_id, enforce_crc,
                              gain, on_row, user) != 0)
        return -1;
    /* Hybrid always captures the BR/EDR grid; BLE fans out inside the
     * window from the shared channelizer. */
    clamp_bredr_window(&channel_count, &bottom_channel);

    session_bredr_config_t bredr_cfg = { .max_ac_errors = session->max_ac_errors };
    session_enable_bredr(session->session, &bredr_cfg, bredr_packet_trampoline, session);
    session_set_bredr_full_clock_solving(session->session, session->full_clock_solving != 0);
    backend_enable_active_info(session);
    if (enable_ble)
    {
        session_ble_config_t ble_cfg = { .enforce_crc = session->enforce_crc,
                                     .phys = session->le_phys };
        session_enable_ble(session->session, &ble_cfg, ble_packet_trampoline, session);
    }
    return backend_session_tune_and_run(session, SESSION_REF_BREDR, bottom_channel,
                                        channel_count);
}

void backend_session_request_stop(backend_session_t *session)
{
    if (!session || !session->session)
        return;
    session_request_stop(session->session);
}

int backend_get_default_device(char *out_type_name, size_t type_len,
                               char *out_id, size_t id_len)
{
    radio_device_type_t type = RADIO_DEVICE_HACKRF;
    char id[256] = {0};

    if ((out_type_name && type_len == 0u) || (out_id && id_len == 0u))
        return -1;

    if (session_get_default_device(&type, id, sizeof(id)) != RADIO_SUCCESS)
        return -1;

    if (out_type_name)
    {
        const char *name = session_device_type_name(type);
        snprintf(out_type_name, type_len, "%s", name ? name : "");
    }
    if (out_id)
        snprintf(out_id, id_len, "%s", id);
    return 0;
}

/* See BACKEND_ID_NS_*: protocol namespace in the high word; 0 stays "none". */
static uint64_t entity_id(unsigned int ns, uint64_t core_id)
{
    return core_id ? ((uint64_t)ns << 32) | (core_id & 0xFFFFFFFFu) : 0u;
}

/* "<IEEE vendor> (NN:NN:UU)" for a full BD_ADDR. */
static void backend_format_oui(backend_entity_t *e, uint32_t lap, uint8_t uap,
                               uint16_t nap)
{
    uint64_t a = ((uint64_t)nap << 32) | ((uint64_t)uap << 24) | (lap & 0xFFFFFFu);
    const char *v = bt_oui_lookup(a);
    snprintf(e->oui, sizeof(e->oui), "%s (%02X:%02X:%02X)",
             v ? v : bt_oui_available() ? "Unregistered" : "No OUI database",
             (unsigned)(nap >> 8), (unsigned)(nap & 0xFFu), uap);
}

size_t backend_session_poll_entities(backend_session_t *session,
                                     backend_entity_t *out, size_t max)
{
    if (!session || !session->session || !out || max == 0u)
        return 0u;

    session_t *s = session->session;
    size_t cap = max;
    size_t n = 0u;

    bredr_device_snapshot_t     *bd = (bredr_device_snapshot_t *)calloc(cap, sizeof(*bd));
    bredr_connection_snapshot_t *bp = (bredr_connection_snapshot_t *)calloc(cap, sizeof(*bp));
    ble_device_snapshot_t       *ld = (ble_device_snapshot_t *)calloc(cap, sizeof(*ld));
    ble_connection_snapshot_t   *lp = (ble_connection_snapshot_t *)calloc(cap, sizeof(*lp));
    bredr_discovered_snapshot_t *dd = (bredr_discovered_snapshot_t *)calloc(cap, sizeof(*dd));
    if (!bd || !bp || !ld || !lp || !dd)
    {
        free(bd); free(bp); free(ld); free(lp); free(dd);
        return 0u;
    }

    size_t nb = session_get_bredr_devices(s, bd, cap);
    size_t np = session_get_bredr_connections(s, bp, cap);
    size_t nl = session_get_ble_devices(s, ld, cap);
    size_t nq = session_get_ble_connections(s, lp, cap);
    size_t nd = session_get_bredr_discovered(s, dd, cap);

    #define EMIT_BASE(e, snap, ns)                                            \
        do {                                                                  \
            (e)->id = entity_id(ns, (snap)->id);                             \
            (e)->kind = (int)(snap)->kind;                                   \
            (e)->rssi_db = (snap)->rssi_db;                                  \
            (e)->rssi_valid = (snap)->rssi_valid;                            \
            (e)->first_seen_ms = (snap)->first_seen_ms;                      \
            (e)->last_seen_ms = (snap)->last_seen_ms;                        \
            (e)->total_packets = (snap)->total_packets;                      \
            (e)->packet_rate = (snap)->packet_rate;                          \
            snprintf((e)->addr, sizeof((e)->addr), "%s", (snap)->addr_str);  \
        } while (0)

    for (size_t i = 0; i < nb && n < cap; i++)
    {
        backend_entity_t *e = &out[n++];
        memset(e, 0, sizeof(*e));
        EMIT_BASE(e, &bd[i], BACKEND_ID_NS_BREDR);
        snprintf(e->proto, sizeof(e->proto), "BR/EDR");
        snprintf(e->device, sizeof(e->device), "%s", bd[i].label);
        e->group_id = entity_id(BACKEND_ID_NS_BREDR, bd[i].connection_id);
        e->lt_slot = (int)bd[i].lt_addr;
        e->esco_state = bd[i].esco_state;
        e->esco_interval_slots = bd[i].esco_interval_slots;
        bool esco_names = bd[i].esco_state == BACKEND_ESCO_YES;
        if (bd[i].lt_addr == BREDR_DEVICE_LT_CENTRAL)
            for (size_t j = 0; j < np; j++)
                if (bp[j].id == bd[i].connection_id)
                    esco_names = bp[j].esco_lt_mask != 0u;
        backend_fill_pkt_types(e, bd[i].type_counts, esco_names);
        snprintf(e->name, sizeof(e->name), "%s", bd[i].name);
        snprintf(e->manufacturer, sizeof(e->manufacturer), "%s", bd[i].manufacturer);
        if (bd[i].lt_addr == BREDR_DEVICE_LT_CENTRAL)
        {
            e->discoverable = bd[i].discoverable;
            backend_fill_active_info(e, &bd[i].remote);
            snprintf(e->device_class, sizeof(e->device_class), "%s",
                     bd[i].device_class);
            if (bd[i].has_cod)
                bt_cod_format_parts(bd[i].cod, e->cod_major, sizeof(e->cod_major),
                                    e->cod_minor, sizeof(e->cod_minor),
                                    e->cod_services, sizeof(e->cod_services));
            /* Paging needs only LAP+UAP, so 00:00 is the usable address
             * until an FHS (or a local adapter) gives the real NAP. */
            snprintf(e->bdaddr, sizeof(e->bdaddr),
                     "%02X:%02X:%02X:%02X:%02X:%02X%s",
                     (unsigned)(bd[i].nap >> 8), (unsigned)(bd[i].nap & 0xFFu),
                     bd[i].uap, (unsigned)((bd[i].lap >> 16) & 0xFFu),
                     (unsigned)((bd[i].lap >> 8) & 0xFFu),
                     (unsigned)(bd[i].lap & 0xFFu),
                     bd[i].nap_source == BREDR_NAP_UNKNOWN ? " (NAP unknown)" : "");
            if (bd[i].nap_source != BREDR_NAP_UNKNOWN)
                backend_format_oui(e, bd[i].lap, bd[i].uap, bd[i].nap);
        }
    }
    for (size_t i = 0; i < np && n < cap; i++)
    {
        backend_entity_t *e = &out[n++];
        memset(e, 0, sizeof(*e));
        EMIT_BASE(e, &bp[i], BACKEND_ID_NS_BREDR);
        snprintf(e->proto, sizeof(e->proto), "BR/EDR");
        snprintf(e->device, sizeof(e->device), "%s", bp[i].label);
        /* Piconet linkage: the connection owns its group. */
        e->group_id = e->id;
        e->lt_slot = DEVICE_LIST_LT_NONE;
        e->inquiry = bredr_lap_is_inquiry(bp[i].lap);
        bredr_format_clock(&bp[i], e->bredr_clock, sizeof(e->bredr_clock));
        e->bredr_clock_valid = bp[i].clk27_valid;
        e->bredr_uap_from_hop = bp[i].uap_from_hop;
        bredr_format_afh_map(&bp[i], e->afh_map, sizeof(e->afh_map));
        e->afh_used = bp[i].afh_used;
        e->afh_unused = bp[i].afh_unused;
        bredr_format_phy_mix(&bp[i], e->phy_mix, sizeof(e->phy_mix));
        /* Basic-rate 0x7 reads EV3 once an LT_ADDR is known to be eSCO (SCO
         * HV3 and eSCO EV3 in one piconet at once is not expected). */
        backend_fill_pkt_types(e, bp[i].type_counts, bp[i].esco_lt_mask != 0u);
        if (bp[i].unidentified_pkts > 0u && e->pkt_type_count < BACKEND_PKT_TYPE_MAX)
        {
            backend_pkt_type_t *t = &e->pkt_types[e->pkt_type_count++];
            snprintf(t->name, sizeof(t->name), "%s", BACKEND_PKT_TYPE_UNIDENTIFIED);
            t->undirected = bp[i].unidentified_pkts;
        }
    }
    for (size_t i = 0; i < nl && n < cap; i++)
    {
        backend_entity_t *e = &out[n++];
        memset(e, 0, sizeof(*e));
        EMIT_BASE(e, &ld[i], BACKEND_ID_NS_LE);
        snprintf(e->proto, sizeof(e->proto), "LE");
        snprintf(e->device, sizeof(e->device), "%s", ld[i].label);
        snprintf(e->addr_type, sizeof(e->addr_type), "%s", ld[i].addr_type);
        snprintf(e->name, sizeof(e->name), "%s", ld[i].name);
        snprintf(e->manufacturer, sizeof(e->manufacturer), "%s",
                 ld[i].manufacturer);
        snprintf(e->services, sizeof(e->services), "%s", ld[i].services);
        snprintf(e->appearance, sizeof(e->appearance), "%s", ld[i].appearance);
        snprintf(e->flags, sizeof(e->flags), "%s", ld[i].flags);
        snprintf(e->device_class, sizeof(e->device_class), "%s", ld[i].device_class);
        if (ld[i].has_cod)
            bt_cod_format_parts(ld[i].cod, e->cod_major, sizeof(e->cod_major),
                                e->cod_minor, sizeof(e->cod_minor),
                                e->cod_services, sizeof(e->cod_services));
        e->tx_power = ld[i].tx_power;
        e->tx_power_valid = ld[i].tx_power_valid;
        e->lt_slot = DEVICE_LIST_LT_NONE;
    }
    for (size_t i = 0; i < nq && n < cap; i++)
    {
        backend_entity_t *e = &out[n++];
        memset(e, 0, sizeof(*e));
        EMIT_BASE(e, &lp[i], BACKEND_ID_NS_LE);
        snprintf(e->proto, sizeof(e->proto), "LE");
        snprintf(e->device, sizeof(e->device), "%s", lp[i].label);
        e->crc_init = lp[i].crc_init;
        e->crc_init_confirmed = lp[i].crc_init_confirmed;
        e->crc_init_candidates = lp[i].candidate_count;
        ble_format_phy_mix(lp[i].phy_packets, e->phy_mix, sizeof(e->phy_mix));
        e->lt_slot = DEVICE_LIST_LT_NONE;
    }

    for (size_t i = 0; i < nd && n < cap; i++)
    {
        backend_entity_t *e = &out[n++];
        memset(e, 0, sizeof(*e));
        EMIT_BASE(e, &dd[i], BACKEND_ID_NS_BREDR);
        snprintf(e->proto, sizeof(e->proto), "BR/EDR");
        snprintf(e->device, sizeof(e->device), "%s", dd[i].label);
        snprintf(e->bdaddr, sizeof(e->bdaddr), "%s", dd[i].addr_str);
        backend_format_oui(e, dd[i].lap, dd[i].uap, dd[i].nap);
        snprintf(e->name, sizeof(e->name), "%s", dd[i].name);
        snprintf(e->manufacturer, sizeof(e->manufacturer), "%s", dd[i].manufacturer);
        snprintf(e->device_class, sizeof(e->device_class), "%s", dd[i].device_class);
        if (dd[i].has_cod)
            bt_cod_format_parts(dd[i].cod, e->cod_major, sizeof(e->cod_major),
                                e->cod_minor, sizeof(e->cod_minor),
                                e->cod_services, sizeof(e->cod_services));
        e->tx_power = dd[i].tx_power;
        e->tx_power_valid = dd[i].tx_power_valid;
        e->lt_slot = DEVICE_LIST_LT_NONE;
        e->discoverable = 1;
        backend_fill_active_info(e, &dd[i].remote);
    }

    #undef EMIT_BASE

    free(bd); free(bp); free(ld); free(lp); free(dd);
    return n;
}

const char *backend_version(void)
{
    return supertooth_get_version();
}

/* ---- Device-list rules (core device_list.c behind the C facade) -------- */

static device_list_node_t node_from_backend(const backend_device_node_t *n)
{
    device_list_node_t c = {
        .kind     = (entity_kind_t)n->kind,
        .id       = n->id,
        .group_id = n->group_id,
        .lt_slot  = n->lt_slot,
        .inquiry  = n->inquiry != 0,
        .esco     = n->esco != 0,
        .is_last_child = n->is_last_child != 0,
        .has_children  = n->has_children != 0,
    };
    return c;
}

int backend_device_is_piconet_connection(const backend_device_node_t *n)
{
    device_list_node_t c = node_from_backend(n);
    return device_list_is_piconet_connection(&c);
}

int backend_device_is_piconet_member(const backend_device_node_t *n)
{
    device_list_node_t c = node_from_backend(n);
    return device_list_is_piconet_member(&c);
}

int backend_device_tree_rank(const backend_device_node_t *n)
{
    device_list_node_t c = node_from_backend(n);
    return device_list_tree_rank(&c);
}

void backend_device_assign_tree_flags(backend_device_node_t *const *rows, size_t n)
{
    if (n == 0u)
        return;
    device_list_node_t *nodes = malloc(n * sizeof(*nodes));
    device_list_node_t **ptrs = malloc(n * sizeof(*ptrs));
    if (nodes && ptrs)
    {
        for (size_t i = 0u; i < n; i++)
        {
            nodes[i] = node_from_backend(rows[i]);
            ptrs[i] = &nodes[i];
        }
        device_list_assign_tree_flags(ptrs, n);
        for (size_t i = 0u; i < n; i++)
        {
            rows[i]->is_last_child = nodes[i].is_last_child;
            rows[i]->has_children = nodes[i].has_children;
        }
    }
    free(ptrs);
    free(nodes);
}

const char *backend_device_type_label(const backend_device_node_t *n,
                                      const char *addr_type)
{
    device_list_node_t c = node_from_backend(n);
    return device_list_type_label(&c, addr_type);
}

void backend_device_identifier(const backend_device_node_t *n, const char *addr,
                               const char *label, const char *name,
                               char *out, size_t cap)
{
    device_list_node_t c = node_from_backend(n);
    device_list_identifier(&c, addr, label, name, out, cap);
}

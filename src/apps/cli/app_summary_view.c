/**
 * @file app_summary_view.c
 * @brief Shared CLI summary table matching the GUI FrameListView columns.
 *
 * Columns: No. | Time | RSSI | Protocol | Ch | Address | Source |
 *          Destination | Type  (GUI minus the Info column).
 *
 * Field derivation mirrors src/apps/gui/backend/backend_api.c row builders
 * (ble_packet_trampoline / bredr_packet_trampoline) so the CLI and GUI agree
 * on Address / Source / Destination / Type for every frame class. The old
 * per-protocol key=value summary lines are replaced outright.
 *
 * Each row is a single printf with precision-truncated string fields, so no
 * packet can wrap onto a second line.
 */
#include "app_summary_view.h"

#include <inttypes.h>
#include <stdio.h>
#include <string.h>

#include "ble_codec.h"
#include "ble_display.h"
#include "bredr_bitstream_decoder.h"
#include "bredr_codec.h"
#include "bredr_display.h"

/* Fixed column widths (data width, excluding the separating space). */
#define SUM_NO_W    6u
#define SUM_TIME_W  12u
#define SUM_RSSI_W   6u
#define SUM_PROTO_W  8u
#define SUM_CH_W     3u
#define SUM_ADDR_W  20u
#define SUM_SRC_W   17u
#define SUM_DST_W   17u
#define SUM_TYPE_W  14u
#define SUM_CLK_W   10u

/* Clock column enabled (set once by the header, before any row). */
static bool s_clock_column;

static void fmt_time(const rx_metadata_t *meta, char *out, size_t n)
{
    double t = 0.0;
    if (meta && meta->radio_sample_rate_hz > 0u)
        t = (double)meta->radio_start_sample_index /
            (double)meta->radio_sample_rate_hz;
    snprintf(out, n, "%.6f", t);
}

static void fmt_rssi(float rssi, char *out, size_t n)
{
    snprintf(out, n, "%.1f", (double)rssi);
}

static void fmt_addr_plain(char *out, size_t n, const ble_address_t *addr)
{
    if (!addr)
    {
        snprintf(out, n, "--");
        return;
    }
    char buf[18];
    ble_format_addr(buf, addr->addr);
    snprintf(out, n, "%s", buf);
}

/* Plain src/dst derivation for BLE advertising PDUs (mirrors
 * backend_api.c set_src_dst, but without the addr_type side channel since
 * the summary table has no Info column). */
static void ble_src_dst(const ble_adv_pdu_t *adv,
                        char *src, size_t src_n,
                        char *dst, size_t dst_n)
{
    const uint8_t t = (uint8_t)(adv->pdu_type & 0x0Fu);
    switch (t)
    {
    case BLE_PDU_ADV_IND:
        fmt_addr_plain(src, src_n, &adv->payload.adv_ind.adv_addr);
        snprintf(dst, dst_n, "Broadcast");
        break;
    case BLE_PDU_ADV_DIRECT_IND:
        fmt_addr_plain(src, src_n, &adv->payload.adv_direct_ind.adv_addr);
        fmt_addr_plain(dst, dst_n, &adv->payload.adv_direct_ind.target_addr);
        break;
    case BLE_PDU_ADV_NONCONN_IND:
        fmt_addr_plain(src, src_n, &adv->payload.adv_nonconn_ind.adv_addr);
        snprintf(dst, dst_n, "Broadcast");
        break;
    case BLE_PDU_SCAN_REQ:
        fmt_addr_plain(src, src_n, &adv->payload.scan_req.scanner_addr);
        fmt_addr_plain(dst, dst_n, &adv->payload.scan_req.adv_addr);
        break;
    case BLE_PDU_SCAN_RSP:
        fmt_addr_plain(src, src_n, &adv->payload.scan_rsp.adv_addr);
        snprintf(dst, dst_n, "--");
        break;
    case BLE_PDU_CONNECT_IND:
        fmt_addr_plain(src, src_n, &adv->payload.connect_ind.init_addr);
        fmt_addr_plain(dst, dst_n, &adv->payload.connect_ind.adv_addr);
        break;
    case BLE_PDU_ADV_SCAN_IND:
        fmt_addr_plain(src, src_n, &adv->payload.adv_scan_ind.adv_addr);
        snprintf(dst, dst_n, "Broadcast");
        break;
    case BLE_PDU_ADV_EXT_IND:
    case BLE_PDU_AUX_CONNECT_RSP:
        if (adv->payload.ext.flags & BLE_EXT_HDR_ADVA)
            fmt_addr_plain(src, src_n, &adv->payload.ext.adv_addr);
        else
            snprintf(src, src_n, "--");
        if (adv->payload.ext.flags & BLE_EXT_HDR_TARGETA)
            fmt_addr_plain(dst, dst_n, &adv->payload.ext.target_addr);
        else
            snprintf(dst, dst_n, t == BLE_PDU_ADV_EXT_IND ? "Broadcast" : "--");
        break;
    default:
        snprintf(src, src_n, "--");
        snprintf(dst, dst_n, "--");
        break;
    }
}

static void print_row(unsigned long no,
                      const char *time_s, const char *rssi_s,
                      const char *proto, unsigned int ch,
                      const char *addr, const char *src,
                      const char *dst, const char *type, const char *clk)
{
    /* Precision caps (%.Ns) truncate over-long fields so each packet stays
     * on exactly one line. */
    if (s_clock_column)
        printf("%-6lu %-12.12s %-6.6s %-8.8s %-3u %-20.20s %-17.17s %-17.17s %-14.14s %-10.10s\n",
               no, time_s, rssi_s, proto, ch, addr, src, dst, type, clk ? clk : "--");
    else
        printf("%-6lu %-12.12s %-6.6s %-8.8s %-3u %-20.20s %-17.17s %-17.17s %-14.14s\n",
               no, time_s, rssi_s, proto, ch, addr, src, dst, type);
}

void app_summary_view_print_header(bool clock_column)
{
    s_clock_column = clock_column;
    printf("%-6s %-12s %-6s %-8s %-3s %-20s %-17s %-17s %-14s",
           "No.", "Time", "RSSI", "Protocol", "Ch",
           "Address", "Source", "Destination", "Type");
    if (clock_column)
        printf(" %-10s", "Clock");
    printf("\n");
    printf("------ ------------ ------ -------- --- -------------------- ----------------- ----------------- --------------%s\n",
           clock_column ? " ----------" : "");
}

void app_summary_view_print_ble_decode_fail(unsigned long packet_no,
                                            const ble_event_t *event)
{
    const rx_metadata_t *m = &event->meta;
    char time_s[32], rssi_s[16], addr[32];

    fmt_time(m, time_s, sizeof(time_s));
    fmt_rssi(m->rssi_dbr, rssi_s, sizeof(rssi_s));
    snprintf(addr, sizeof(addr), "0x%08" PRIX32, event->frame.access_address);

    print_row(packet_no, time_s, rssi_s, "LE", m->channel_index,
              addr, "--", "--", "DECODE_FAIL", NULL);
}

void app_summary_view_print_ble(unsigned long packet_no,
                                const ble_event_t *event)
{
    const rx_metadata_t *m = &event->meta;
    ble_packet_t pkt;
    char time_s[32], rssi_s[16], addr[32];
    char src[32], dst[32], type[32];

    if (ble_decode_frame(&event->frame, m->channel_index, &pkt) != 0)
    {
        app_summary_view_print_ble_decode_fail(packet_no, event);
        return;
    }

    fmt_time(m, time_s, sizeof(time_s));
    fmt_rssi(m->rssi_dbr, rssi_s, sizeof(rssi_s));
    snprintf(addr, sizeof(addr), "0x%08" PRIX32, event->frame.access_address);

    if (!pkt.is_adv_pdu)
    {
        print_row(packet_no, time_s, rssi_s, "LE", m->channel_index,
                  addr, "--", "--", "LL_DATA", NULL);
        return;
    }

    snprintf(type, sizeof(type), "%s",
             ble_pdu_type_name(pkt.pdu.adv.pdu_type));
    ble_src_dst(&pkt.pdu.adv, src, sizeof(src), dst, sizeof(dst));

    print_row(packet_no, time_s, rssi_s, "LE", m->channel_index,
              addr, src, dst, type, NULL);
}

void app_summary_view_print_bredr(unsigned long packet_no,
                                  const bredr_event_t *event,
                                  const bredr_connection_snapshot_t *connection)
{
    const bredr_frame_t *frame = &event->frame;
    const rx_metadata_t *m = &event->meta;
    char time_s[32], rssi_s[16], addr[32];
    char src[32], dst[32], type[32];
    uint32_t lap = frame->lap & BREDR_LAP_MASK;

    fmt_time(m, time_s, sizeof(time_s));
    fmt_rssi(m->rssi_dbr, rssi_s, sizeof(rssi_s));

    bredr_format_bdaddr(addr, sizeof(addr), lap,
                        connection ? connection->uap : 0u,
                        connection && connection->uap_valid);

    snprintf(src, sizeof(src), "--");
    snprintf(dst, sizeof(dst), "--");
    snprintf(type, sizeof(type), "--");

    bredr_packet_t pkt;
    if (bredr_decode_with_connection(frame, connection, m, &pkt) == 0)
    {
        snprintf(type, sizeof(type), "%s",
                 bredr_packet_type_name_phy(pkt.header.type, pkt.phy));
        bredr_format_direction(&pkt.header, connection->central_clk_1_6,
                               src, sizeof(src), dst, sizeof(dst));
    }
    char clk[16] = "--";
    if (bredr_lap_is_inquiry(lap))
        snprintf(type, sizeof(type), "INQUIRY");
    else if (connection)
        bredr_format_clock(connection, clk, sizeof(clk));

    print_row(packet_no, time_s, rssi_s, "BR/EDR", m->channel_index,
              addr, src, dst, type, clk);
}

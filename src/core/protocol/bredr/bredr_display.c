/**
 * @file bredr_display.c
 * @brief BR/EDR presentation helpers (see bredr_display.h).
 */

#include "bredr_display.h"

#include <inttypes.h>
#include <stdio.h>
#include <string.h>

#include "bredr_link.h"
#include "phy.h"

/** Mask for the 54 raw header bits in bredr_frame_t.header_raw. */

int bredr_decode_with_connection(const bredr_frame_t *frame,
                                 const bredr_connection_snapshot_t *conn,
                                 const rx_metadata_t *meta,
                                 bredr_packet_t *out)
{
    if (conn && conn->uap_valid && conn->clk_known && meta &&
        meta->radio_sample_rate_hz != 0u)
    {
        int rc = bredr_decode_frame(frame, conn->uap, conn->central_clk_1_6, out);
        /* The link uses EDR: an EDR-capable TYPE whose signal was ambiguous
         * is EDR too (decode again so the payload is not read as GFSK). */
        if (rc == 0 && out->phy == RECEIVER_PHY_UNKNOWN && conn->edr_seen &&
            bredr_phy_is_edr(bredr_edr_type_phy(out->header.type)))
        {
            bredr_frame_t edr = *frame;
            edr.phy = bredr_edr_type_phy(out->header.type);
            rc = bredr_decode_frame(&edr, conn->uap, conn->central_clk_1_6, out);
        }
        return rc;
    }

    memset(out, 0, sizeof(*out));
    if (frame && frame->has_header)
        out->limit = BREDR_DECODE_LIMIT_MISSING_CONTEXT;
    return -1;
}

void bredr_format_direction(const bredr_decoded_header_t *hdr, uint8_t clk6,
                            char *src, size_t src_len,
                            char *dst, size_t dst_len)
{
    char peer[16];
    unsigned int lt_addr = hdr->lt_addr & 0x07u;
    if (lt_addr == 0u)
        snprintf(peer, sizeof(peer), "Broadcast");
    else
        snprintf(peer, sizeof(peer), "LT_ADDR %u", lt_addr);

    int central_tx = (clk6 & 1u) == 0u;
    snprintf(src, src_len, "%s", central_tx ? "Central" : peer);
    snprintf(dst, dst_len, "%s", central_tx ? peer : "Central");
}

static const char *tracking_state_desc(int tracking_state)
{
    if (tracking_state < 0)
        return "CLK1-6 never found";
    if (tracking_state == 0)
        return "CLK1-6 reacquire required";
    if (tracking_state >= BREDR_TRACKING_MAX)
        return "strong lock";
    return "tracking";
}

/* Hex dump as "label: XX XX ...", 16 bytes per line, at most @p max_show. */
static void print_hex_line(const char *label, const uint8_t *data,
                           unsigned int len, unsigned int max_show)
{
    printf("%-13s:", label);
    if (!data || len == 0u)
    {
        printf(" (none)\n");
        return;
    }
    unsigned int show = len < max_show ? len : max_show;
    for (unsigned int i = 0u; i < show; i++)
    {
        if (i != 0u && (i % 16u) == 0u)
            printf("\n              ");
        printf(" %02X", data[i]);
    }
    if (len > show)
        printf(" ...");
    printf("\n");
}

/* Raw (still whitened) payload preview. */
static void print_payload_preview(const bredr_frame_t *frame)
{
    unsigned int bytes = bredr_frame_air_payload_bytes(frame);
    if (bytes == 0u)
    {
        printf("Payload      : (none)\n");
        return;
    }
    unsigned int show = bytes < 32u ? bytes : 32u;
    printf("Payload      :");
    for (unsigned int i = 0; i < show; i++)
    {
        if (i != 0u && (i % 16u) == 0u)
            printf("\n               %02X", frame->air_payload[i]);
        else
            printf(" %02X", frame->air_payload[i]);
    }
    if (bytes > show)
        printf("...");
    printf("\n");
}

/* "FEC : 1/3 [N Valid]" counting blocks received without errors. */
static void print_fec(const bredr_frame_t *frame, const bredr_type_info_t *info)
{
    if (info->fec == BREDR_FEC_MODE_NONE || !frame || info->max_air_bits == 0u)
    {
        printf("FEC          : None\n");
        return;
    }
    int valid = bredr_fec_count_valid_blocks(info->fec, frame->air_payload,
                                             info->max_air_bits);
    printf("FEC          : %s [%d Valid]\n",
           info->fec == BREDR_FEC_MODE_1_3 ? "1/3" : "2/3",
           valid >= 0 ? valid : 0);
}

static void print_decoded_payload(const bredr_packet_t *packet,
                                  const bredr_frame_t *frame)
{
    const bredr_type_info_t *info = bredr_type_info(packet->header.type);

    printf("\n[Decoded Payload Info]\n");
    printf("Family       : %s\n", bredr_payload_family_name(packet->family));

    switch (packet->family)
    {
    case BREDR_PAYLOAD_FAMILY_ACL:
    {
        const bredr_acl_payload_t *acl = &packet->payload.acl;
        uint8_t llid = (uint8_t)(acl->llid & 0x03u);
        printf("LLID         : %u [%s]%s\n", (unsigned int)llid,
               bredr_llid_name(llid), llid == 0u ? " (likely encrypted)" : "");
        printf("ACL FLOW     : %u\n", acl->flow & 1u);
        if (packet->limit == BREDR_DECODE_LIMIT_IMPOSSIBLE_ACL_LENGTH)
            printf("ACL Length   : %u [impossible for %s] (likely encrypted)\n",
                   acl->length, info->name);
        else
            printf("ACL Length   : %u bytes\n", acl->length);
        print_fec(frame, info);
        if (acl->has_crc)
            printf("ACL CRC      : 0x%04X [%s]%s\n", acl->crc,
                   acl->crc_ok ? "PASS" : "FAIL",
                   acl->crc_ok ? "" : " (likely encrypted)");
        else if (!info->has_crc && packet->status == BREDR_DECODE_FULL_PAYLOAD)
            printf("ACL CRC      : none (%s carries no CRC)\n", info->name);
        if (packet->status == BREDR_DECODE_FULL_PAYLOAD)
            print_hex_line("ACL Payload", acl->user_payload, acl->length, 24u);
        break;
    }
    case BREDR_PAYLOAD_FAMILY_SCO:
    case BREDR_PAYLOAD_FAMILY_ESCO:
    {
        const bredr_sync_packet_t *sync = &packet->payload.sync;
        printf("Sync Length  : %u bytes\n", sync->payload_bytes);
        if (sync->has_crc)
            printf("Sync CRC     : 0x%04X [%s]\n", sync->crc,
                   sync->crc_ok ? "PASS" : "FAIL");
        else if (sync->is_esco)
            printf("CRC          : [Fail] (not found, likely encrypted)\n");
        print_fec(frame, info);
        if (packet->status == BREDR_DECODE_FULL_PAYLOAD)
            print_hex_line(sync->is_esco ? "eSCO Payload" : "SCO Payload",
                           sync->payload, sync->payload_bytes, 24u);
        break;
    }
    case BREDR_PAYLOAD_FAMILY_CONTROL:
        printf("Payload      : (none)\n");
        printf("FEC          : None\n");
        break;
    default:
        printf("FEC          : None\n");
        break;
    }

    if (packet->limit != BREDR_DECODE_LIMIT_NONE &&
        packet->limit != BREDR_DECODE_LIMIT_IMPOSSIBLE_ACL_LENGTH)
        printf("Decode       : %s\n", bredr_decode_limit_desc(packet->limit));
}

static void print_header(const bredr_packet_t *packet)
{
    const bredr_decoded_header_t *h = &packet->header;
    printf("\n[Decoded Header Info]\n");
    printf("HEC          : 0x%02X [PASS]\n", h->hec);
    if (h->type == BREDR_PT_HV3 && packet->family == BREDR_PAYLOAD_FAMILY_ESCO &&
        !bredr_phy_is_edr(packet->phy))
        printf("TYPE         : %u [HV3/EV3]\n", h->type);
    else
        printf("TYPE         : %u [%s]\n", h->type,
               bredr_packet_type_name_phy(h->type, packet->phy));
    printf("LT_ADDR      : %u\n", h->lt_addr & 0x07u);
    printf("FLOW         : %u\n", h->flow & 1u);
    printf("ARQN         : %u\n", h->arqn & 1u);
    printf("SEQN         : %u\n", h->seqn & 1u);
}

void bredr_format_afh_map(const bredr_connection_snapshot_t *conn, char *out,
                          size_t cap)
{
    if (!out || cap == 0u)
        return;
    size_t n = 0u;
    for (unsigned int ch = 0; ch < BREDR_HOP_CHANNELS && n + 1u < cap; ch++)
    {
        uint8_t st = conn ? conn->afh_map[ch] : BREDR_AFH_UNKNOWN;
        out[n++] = st == BREDR_AFH_USED ? '#' : st == BREDR_AFH_UNUSED ? '.' : '?';
    }
    out[n] = '\0';
}

void bredr_format_clock(const bredr_connection_snapshot_t *conn, char *out,
                        size_t cap)
{
    if (!out || cap == 0u)
        return;
    if (conn && conn->clk27_valid)
        snprintf(out, cap, "0x%07" PRIX32, (conn->clk27_1 << 1) & 0xFFFFFFFu);
    else if (conn && conn->hop_state == BREDR_HOP_SEARCHING)
        snprintf(out, cap, "solving");
    else
        snprintf(out, cap, "--");
}

void bredr_format_phy_mix(const bredr_connection_snapshot_t *conn, char *out,
                          size_t cap)
{
    if (!out || cap == 0u)
        return;
    out[0] = '\0';
    static const char *const names[5] = {"BR", "EDR 2M", "EDR 3M", "EDR", "?"};
    _Static_assert(sizeof(names) / sizeof(names[0]) ==
                       sizeof(conn->phy_packets) / sizeof(conn->phy_packets[0]),
                   "one name per PHY counter");
    size_t len = 0u;
    for (unsigned int i = 0u; conn && i < 5u; i++)
    {
        if (!conn->phy_packets[i] || len >= cap)
            continue;
        int w = snprintf(out + len, cap - len, "%s%s %lu", len ? ", " : "",
                         names[i], conn->phy_packets[i]);
        if (w > 0)
            len += (size_t)w;
    }
    if (!len)
        snprintf(out, cap, "--");
}

void bredr_print_packet_details(const bredr_frame_t *frame,
                                const bredr_connection_snapshot_t *conn,
                                const rx_metadata_t *meta)
{
    bredr_packet_t packet;
    int decoded = frame->has_header &&
                  bredr_decode_with_connection(frame, conn, meta, &packet) == 0;

    printf("\n[%s Packet Info]\n",
           frame->has_header ? "BR/EDR Data" : "BR/EDR Inquiry");
    /* The decoded header refines the signal's verdict (EDR rate from TYPE). */
    printf("PHY          : %s\n",
           receiver_phy_name(decoded ? packet.phy : frame->phy));
    printf("LAP          : 0x%06" PRIX32 "\n", frame->lap & BREDR_LAP_MASK);
    if (!frame->has_header)
    {
        printf("HEADER       : (none — shortened access code)\n");
        return;
    }
    printf("HEADER       : 0x%014" PRIX64 "\n", (uint64_t)(frame->header_raw & BREDR_HEADER_FEC_MASK));
    if (decoded)
        print_header(&packet);

    int full = (packet.status == BREDR_DECODE_FULL_PAYLOAD);
    if (full || (packet.family == BREDR_PAYLOAD_FAMILY_ACL &&
                 packet.status == BREDR_DECODE_PARTIAL_PAYLOAD))
        print_decoded_payload(&packet, frame);

    if (!full)
    {
        print_payload_preview(frame);
        if (packet.limit != BREDR_DECODE_LIMIT_NONE &&
            packet.limit != BREDR_DECODE_LIMIT_IMPOSSIBLE_ACL_LENGTH)
            printf("Decode       : %s\n", bredr_decode_limit_desc(packet.limit));
        else if (!decoded)
            printf("Decode       : raw packet only\n");
    }

    if (conn)
    {
        printf("\n[Connection Info]\n");
        printf("Packets      : %lu\n", conn->total_packets);
        char mix[96];
        bredr_format_phy_mix(conn, mix, sizeof(mix));
        printf("PHYs         : %s\n", mix);
        if (conn->uap_valid)
            printf("UAP          : 0x%02X\n", conn->uap);
        else
            printf("UAP          : 0x??\n");
        printf("Tracking     : %d [%s]\n", conn->tracking_state,
               tracking_state_desc(conn->tracking_state));
        if (conn->clk_known)
            printf("CLK1-6       : %u\n", conn->central_clk_1_6);
        else
            printf("CLK1-6       : ??\n");
        char clk[16];
        bredr_format_clock(conn, clk, sizeof(clk));
        printf("CLK          : %s%s\n", clk,
               conn->uap_from_hop ? " (UAP chosen from hop sequence)" : "");
        if (conn->clk27_valid)
        {
            char map[BREDR_HOP_CHANNELS + 1];
            bredr_format_afh_map(conn, map, sizeof(map));
            printf("AFH          : %d used, %d unused, %d unknown\n", conn->afh_used,
                   conn->afh_unused,
                   BREDR_HOP_CHANNELS - conn->afh_used - conn->afh_unused);
            printf("AFH map      : %s\n", map);
        }
    }
}

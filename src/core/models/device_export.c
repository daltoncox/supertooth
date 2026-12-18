/**
 * @file models/device_export.c
 * @brief Device-list records -> CSV / JSON (see device_export.h).
 *
 * One column table drives the CSV header and rows and the JSON scalar keys,
 * so the two formats cannot drift apart: col_value() gives a column's typed
 * value (or null) for a record, and each writer renders it.
 */
#include "device_export.h"

#include <ctype.h>
#include <errno.h>
#include <inttypes.h>
#include <math.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <time.h>
#include <unistd.h>

#include "bredr_link.h"
#include "bt_lmp.h"

/* ---------------------------------------------------------------------------
 * Columns
 * ---------------------------------------------------------------------------*/

enum
{
    COL_F_LIST     = 1u << 0, /**< ", "-separated list: JSON array */
    COL_F_CSV_ONLY = 1u << 1, /**< JSON carries it in a nested field */
};

typedef enum
{
    COL_ID, COL_PARENT_ID, COL_KIND, COL_PROTOCOL, COL_TYPE, COL_IDENTIFIER,
    COL_LABEL, COL_ADDRESS, COL_ROLE, COL_LT_ADDR, COL_INQUIRY,
    COL_BD_ADDR, COL_NAP_KNOWN, COL_NAP_SOURCE, COL_OUI, COL_LAP, COL_UAP,
    COL_UAP_FROM_HOP, COL_LOCAL_ADAPTER, COL_DISCOVERABLE, COL_ADDR_TYPE,
    COL_NAME, COL_MANUFACTURER, COL_SERVICES, COL_APPEARANCE, COL_FLAGS,
    COL_CLASS_OF_DEVICE, COL_COD, COL_COD_MAJOR, COL_COD_MINOR, COL_COD_SERVICES,
    COL_TX_POWER, COL_RSSI, COL_FIRST_SEEN, COL_LAST_SEEN, COL_FIRST_SEEN_MS,
    COL_LAST_SEEN_MS, COL_TOTAL_PACKETS, COL_PACKET_RATE,
    COL_ACCESS_ADDRESS, COL_CRC_INIT, COL_CRC_INIT_CONFIRMED,
    COL_CRC_INIT_CANDIDATES, COL_LE_CENTRAL_ID, COL_LE_PERIPHERAL_ID,
    COL_CLOCK_KNOWN, COL_TRACKING_STATE, COL_HOP_STATE, COL_BREDR_CLOCK,
    COL_CLOCK_LOCKED, COL_AFH_USED, COL_AFH_UNUSED, COL_AFH_MAP, COL_EDR_SEEN,
    COL_PHY_MIX, COL_TRANSPORT, COL_ESCO_INTERVAL,
    COL_ACTIVE_STATE, COL_ACTIVE_STATUS, COL_ACTIVE_ATTEMPTS,
    COL_ACTIVE_ROLE_SWITCHES, COL_ACTIVE_ERROR, COL_LMP_VERSION,
    COL_LMP_FEATURES_P0, COL_LMP_FEATURES_P1, COL_LMP_FEATURES_P2,
    COL_COUNT
} col_id_t;

typedef struct
{
    const char  *name;
    unsigned int flags;
} col_def_t;

static const col_def_t k_cols[COL_COUNT] = {
    [COL_ID]                  = {"id", 0},
    [COL_PARENT_ID]           = {"parent_id", 0},
    [COL_KIND]                = {"kind", 0},
    [COL_PROTOCOL]            = {"protocol", 0},
    [COL_TYPE]                = {"type", 0},
    [COL_IDENTIFIER]          = {"identifier", 0},
    [COL_LABEL]               = {"label", 0},
    [COL_ADDRESS]             = {"address", 0},
    [COL_ROLE]                = {"role", 0},
    [COL_LT_ADDR]             = {"lt_addr", 0},
    [COL_INQUIRY]             = {"inquiry", 0},
    [COL_BD_ADDR]             = {"bd_addr", 0},
    [COL_NAP_KNOWN]           = {"nap_known", 0},
    [COL_NAP_SOURCE]          = {"nap_source", 0},
    [COL_OUI]                 = {"oui", 0},
    [COL_LAP]                 = {"lap", 0},
    [COL_UAP]                 = {"uap", 0},
    [COL_UAP_FROM_HOP]        = {"uap_from_hop", 0},
    [COL_LOCAL_ADAPTER]       = {"local_adapter", 0},
    [COL_DISCOVERABLE]        = {"discoverable", 0},
    [COL_ADDR_TYPE]           = {"addr_type", 0},
    [COL_NAME]                = {"name", 0},
    [COL_MANUFACTURER]        = {"manufacturer", 0},
    [COL_SERVICES]            = {"services", COL_F_LIST},
    [COL_APPEARANCE]          = {"appearance", 0},
    [COL_FLAGS]               = {"flags", COL_F_LIST},
    [COL_CLASS_OF_DEVICE]     = {"class_of_device", 0},
    [COL_COD]                 = {"cod", 0},
    [COL_COD_MAJOR]           = {"cod_major", 0},
    [COL_COD_MINOR]           = {"cod_minor", 0},
    [COL_COD_SERVICES]        = {"cod_services", COL_F_LIST},
    [COL_TX_POWER]            = {"tx_power_dbm", 0},
    [COL_RSSI]                = {"rssi_dbm", 0},
    [COL_FIRST_SEEN]          = {"first_seen", 0},
    [COL_LAST_SEEN]           = {"last_seen", 0},
    [COL_FIRST_SEEN_MS]       = {"first_seen_ms", 0},
    [COL_LAST_SEEN_MS]        = {"last_seen_ms", 0},
    [COL_TOTAL_PACKETS]       = {"total_packets", 0},
    [COL_PACKET_RATE]         = {"packet_rate", 0},
    [COL_ACCESS_ADDRESS]      = {"access_address", 0},
    [COL_CRC_INIT]            = {"crc_init", 0},
    [COL_CRC_INIT_CONFIRMED]  = {"crc_init_confirmed", 0},
    [COL_CRC_INIT_CANDIDATES] = {"crc_init_candidates", 0},
    [COL_LE_CENTRAL_ID]       = {"le_central_id", 0},
    [COL_LE_PERIPHERAL_ID]    = {"le_peripheral_id", 0},
    [COL_CLOCK_KNOWN]         = {"clock_known", 0},
    [COL_TRACKING_STATE]      = {"tracking_state", 0},
    [COL_HOP_STATE]           = {"hop_state", 0},
    [COL_BREDR_CLOCK]         = {"bredr_clock", 0},
    [COL_CLOCK_LOCKED]        = {"clock_locked", 0},
    [COL_AFH_USED]            = {"afh_used", 0},
    [COL_AFH_UNUSED]          = {"afh_unused", 0},
    [COL_AFH_MAP]             = {"afh_map", 0},
    [COL_EDR_SEEN]            = {"edr_seen", 0},
    [COL_PHY_MIX]             = {"phy_mix", 0},
    [COL_TRANSPORT]           = {"transport", 0},
    [COL_ESCO_INTERVAL]       = {"esco_interval_slots", 0},
    [COL_ACTIVE_STATE]        = {"active_state", 0},
    [COL_ACTIVE_STATUS]       = {"active_status", 0},
    [COL_ACTIVE_ATTEMPTS]     = {"active_attempts", 0},
    [COL_ACTIVE_ROLE_SWITCHES] = {"active_role_switches", 0},
    [COL_ACTIVE_ERROR]        = {"active_error", 0},
    [COL_LMP_VERSION]         = {"lmp_version", 0},
    [COL_LMP_FEATURES_P0]     = {"lmp_features_p0", COL_F_CSV_ONLY},
    [COL_LMP_FEATURES_P1]     = {"lmp_features_p1", COL_F_CSV_ONLY},
    [COL_LMP_FEATURES_P2]     = {"lmp_features_p2", COL_F_CSV_ONLY},
};

size_t device_export_csv_column_count(void)
{
    return COL_COUNT;
}

const char *device_export_csv_column_name(size_t i)
{
    return i < COL_COUNT ? k_cols[i].name : NULL;
}

/* ---------------------------------------------------------------------------
 * Typed values
 * ---------------------------------------------------------------------------*/

typedef enum { V_NULL, V_STR, V_INT, V_UINT, V_BOOL, V_REAL1 } val_type_t;

typedef struct
{
    val_type_t  t;
    const char *s;
    int64_t     i;
    uint64_t    u;
    double      d;
    char        buf[64]; /* backing store for formatted strings */
} col_val_t;

static bool is_member(const device_record_t *r)  { return r->kind == ENTITY_BREDR_DEVICE; }
static bool is_central(const device_record_t *r)
{
    return is_member(r) && r->lt_slot == DEVICE_RECORD_LT_CENTRAL;
}
static bool is_lt_addr(const device_record_t *r)
{
    return is_member(r) && r->lt_slot >= 0 && r->lt_slot < 8;
}
static bool is_piconet(const device_record_t *r) { return r->kind == ENTITY_BREDR_CONNECTION; }
static bool is_le_conn(const device_record_t *r) { return r->kind == ENTITY_BLE_CONNECTION; }
static bool is_bredr(const device_record_t *r)
{
    return r->kind == ENTITY_BREDR_DEVICE || r->kind == ENTITY_BREDR_CONNECTION ||
           r->kind == ENTITY_BREDR_DISCOVERED;
}

static void v_str(col_val_t *v, const char *s)
{
    if (s && s[0])
    {
        v->t = V_STR;
        v->s = s;
    }
}
static void v_fmt(col_val_t *v, const char *fmt, unsigned long long x)
{
    snprintf(v->buf, sizeof(v->buf), fmt, x);
    v->t = V_STR;
    v->s = v->buf;
}
static void v_uint(col_val_t *v, uint64_t u)  { v->t = V_UINT; v->u = u; }
static void v_int(col_val_t *v, int64_t i)    { v->t = V_INT; v->i = i; }
static void v_bool(col_val_t *v, bool b)      { v->t = V_BOOL; v->u = b ? 1u : 0u; }

/* ISO-8601 UTC with milliseconds; null for 0 (unknown). */
static void v_time(col_val_t *v, uint64_t ms)
{
    if (ms == 0u)
        return;
    time_t sec = (time_t)(ms / 1000u);
    struct tm tmv;
    if (!gmtime_r(&sec, &tmv))
        return;
    size_t len = strftime(v->buf, sizeof(v->buf), "%Y-%m-%dT%H:%M:%S", &tmv);
    snprintf(v->buf + len, sizeof(v->buf) - len, ".%03uZ", (unsigned)(ms % 1000u));
    v->t = V_STR;
    v->s = v->buf;
}

/* "--" is the display placeholder for "nothing yet". */
static void v_display(col_val_t *v, const char *s)
{
    if (s && strcmp(s, "--") != 0)
        v_str(v, s);
}

static const char *kind_name(entity_kind_t k)
{
    switch (k)
    {
    case ENTITY_BREDR_DEVICE:     return "bredr_member";
    case ENTITY_BREDR_CONNECTION: return "bredr_piconet";
    case ENTITY_BLE_DEVICE:       return "le_advertiser";
    case ENTITY_BLE_CONNECTION:   return "le_connection";
    case ENTITY_BREDR_DISCOVERED: return "bredr_discoverable";
    }
    return "unknown";
}

static const char *nap_source_name(int s)
{
    switch (s)
    {
    case BREDR_NAP_LOCAL:   return "local_adapter";
    case BREDR_NAP_FHS:     return "fhs";
    case BREDR_NAP_HCI:     return "hci";
    case BREDR_NAP_INQUIRY: return "inquiry";
    }
    return NULL;
}

static const char *active_state_name(int s)
{
    switch (s)
    {
    case BREDR_REMOTE_INFO_PENDING:  return "pending";
    case BREDR_REMOTE_INFO_QUERYING: return "querying";
    case BREDR_REMOTE_INFO_COMPLETE: return "complete";
    case BREDR_REMOTE_INFO_GAVE_UP:  return "gave_up";
    }
    return NULL;
}

static void lmp_page_hex(const device_record_t *r, unsigned int p, char *out, size_t cap)
{
    size_t len = 0u;
    out[0] = '\0';
    for (unsigned int b = 0; b < 8u && len < cap; b++)
        len += (size_t)snprintf(out + len, cap - len, "%s%02x", b ? " " : "",
                                r->lmp_features[p][b]);
}

static void col_value(col_id_t c, const device_record_t *r, col_val_t *v)
{
    memset(v, 0, offsetof(col_val_t, buf));
    v->buf[0] = '\0';
    v->t = V_NULL;

    switch (c)
    {
    case COL_ID:         v_uint(v, r->id); break;
    case COL_PARENT_ID:  if (is_member(r) && r->group_id) v_uint(v, r->group_id); break;
    case COL_KIND:       v_str(v, kind_name(r->kind)); break;
    case COL_PROTOCOL:   v_str(v, r->proto); break;
    case COL_TYPE:       v_str(v, r->type); break;
    case COL_IDENTIFIER: v_str(v, r->identifier); break;
    case COL_LABEL:      v_str(v, r->label); break;
    case COL_ADDRESS:    v_str(v, r->addr); break;
    case COL_ROLE:
        if (is_member(r))
            v_str(v, is_central(r) ? "central" : "peripheral");
        break;
    case COL_LT_ADDR:    if (is_lt_addr(r)) v_int(v, r->lt_slot); break;
    case COL_INQUIRY:    if (is_piconet(r)) v_bool(v, r->inquiry); break;
    case COL_BD_ADDR:    v_str(v, r->bdaddr); break;
    case COL_NAP_KNOWN:  if (r->bdaddr[0]) v_bool(v, r->nap_known); break;
    case COL_NAP_SOURCE: if (r->bdaddr[0]) v_str(v, nap_source_name(r->nap_source)); break;
    case COL_OUI:        v_str(v, r->oui); break;
    case COL_LAP:        if (r->has_lap) v_fmt(v, "0x%06llX", r->lap); break;
    case COL_UAP:        if (r->has_lap && r->uap_valid) v_fmt(v, "0x%02llX", r->uap); break;
    case COL_UAP_FROM_HOP: if (is_piconet(r)) v_bool(v, r->uap_from_hop); break;
    case COL_LOCAL_ADAPTER: if (is_central(r)) v_bool(v, r->local_adapter); break;
    case COL_DISCOVERABLE: if (is_bredr(r) && !is_lt_addr(r)) v_bool(v, r->discoverable); break;
    case COL_ADDR_TYPE:  v_str(v, r->addr_type); break;
    case COL_NAME:       v_str(v, r->name); break;
    case COL_MANUFACTURER: v_str(v, r->manufacturer); break;
    case COL_SERVICES:   v_str(v, r->services); break;
    case COL_APPEARANCE: v_str(v, r->appearance); break;
    case COL_FLAGS:      v_str(v, r->flags); break;
    case COL_CLASS_OF_DEVICE: v_str(v, r->device_class); break;
    case COL_COD:        if (r->has_cod) v_fmt(v, "0x%06llX", r->cod); break;
    case COL_COD_MAJOR:  v_str(v, r->cod_major); break;
    case COL_COD_MINOR:  v_str(v, r->cod_minor); break;
    case COL_COD_SERVICES: v_str(v, r->cod_services); break;
    case COL_TX_POWER:   if (r->tx_power_valid) v_int(v, r->tx_power); break;
    case COL_RSSI:
        if (r->rssi_valid && isfinite(r->rssi_db))
        {
            v->t = V_REAL1;
            v->d = r->rssi_db;
        }
        break;
    case COL_FIRST_SEEN: v_time(v, r->first_seen_ms); break;
    case COL_LAST_SEEN:  v_time(v, r->last_seen_ms); break;
    case COL_FIRST_SEEN_MS: if (r->first_seen_ms) v_uint(v, r->first_seen_ms); break;
    case COL_LAST_SEEN_MS:  if (r->last_seen_ms) v_uint(v, r->last_seen_ms); break;
    case COL_TOTAL_PACKETS: v_uint(v, r->total_packets); break;
    case COL_PACKET_RATE:   v_uint(v, r->packet_rate); break;
    case COL_ACCESS_ADDRESS: if (is_le_conn(r)) v_fmt(v, "0x%08llX", r->access_address); break;
    case COL_CRC_INIT:
        if (is_le_conn(r) && r->crc_init)
            v_fmt(v, "0x%06llX", r->crc_init);
        break;
    case COL_CRC_INIT_CONFIRMED: if (is_le_conn(r)) v_bool(v, r->crc_init_confirmed); break;
    case COL_CRC_INIT_CANDIDATES: if (is_le_conn(r)) v_uint(v, r->crc_init_candidates); break;
    case COL_LE_CENTRAL_ID:    if (r->le_central_id) v_uint(v, r->le_central_id); break;
    case COL_LE_PERIPHERAL_ID: if (r->le_peripheral_id) v_uint(v, r->le_peripheral_id); break;
    case COL_CLOCK_KNOWN:    if (is_piconet(r)) v_bool(v, r->clk_known); break;
    case COL_TRACKING_STATE: if (is_piconet(r)) v_int(v, r->tracking_state); break;
    case COL_HOP_STATE:
        if (is_piconet(r))
            v_str(v, r->hop_state == 2 ? "locked" : r->hop_state == 1 ? "searching" : "idle");
        break;
    case COL_BREDR_CLOCK:  if (is_piconet(r)) v_display(v, r->bredr_clock); break;
    case COL_CLOCK_LOCKED: if (is_piconet(r)) v_bool(v, r->clock_locked); break;
    case COL_AFH_USED:     if (is_piconet(r)) v_int(v, r->afh_used); break;
    case COL_AFH_UNUSED:   if (is_piconet(r)) v_int(v, r->afh_unused); break;
    case COL_AFH_MAP:      if (is_piconet(r)) v_str(v, r->afh_map); break;
    case COL_EDR_SEEN:     if (is_piconet(r)) v_bool(v, r->edr_seen); break;
    case COL_PHY_MIX:      v_display(v, r->phy_mix); break;
    case COL_TRANSPORT:
        if (is_lt_addr(r))
            v_str(v, r->esco_state == BREDR_ESCO_YES           ? "eSCO"
                     : r->esco_state == BREDR_ESCO_SCO_OR_ESCO ? "SCO or eSCO"
                                                              : "ACL");
        break;
    case COL_ESCO_INTERVAL:
        if (is_lt_addr(r) && r->esco_interval_slots)
            v_uint(v, r->esco_interval_slots);
        break;
    case COL_ACTIVE_STATE:    v_str(v, active_state_name(r->active_state)); break;
    case COL_ACTIVE_STATUS:   v_str(v, r->active_status); break;
    case COL_ACTIVE_ATTEMPTS: if (r->active_state) v_uint(v, r->active_attempts); break;
    case COL_ACTIVE_ROLE_SWITCHES:
        if (r->active_state)
            v_uint(v, r->active_role_switches);
        break;
    case COL_ACTIVE_ERROR:    v_str(v, r->active_error); break;
    case COL_LMP_VERSION:     v_str(v, r->lmp_version); break;
    case COL_LMP_FEATURES_P0:
    case COL_LMP_FEATURES_P1:
    case COL_LMP_FEATURES_P2:
    {
        unsigned int p = (unsigned int)(c - COL_LMP_FEATURES_P0);
        if (r->lmp_pages_valid & (1u << p))
        {
            lmp_page_hex(r, p, v->buf, sizeof(v->buf));
            v->t = V_STR;
            v->s = v->buf;
        }
        break;
    }
    case COL_COUNT:
        break;
    }
}

/* ---------------------------------------------------------------------------
 * UTF-8: strings from the air may hold invalid sequences; both writers
 * replace each bad byte with U+FFFD so the output stays valid UTF-8.
 * ---------------------------------------------------------------------------*/

/* Length of the valid UTF-8 sequence at @p s (1..4), or 0 if invalid. */
static size_t utf8_seq_len(const unsigned char *s)
{
    unsigned char c = s[0];
    if (c < 0x80u)
        return 1u;
    size_t n;
    uint32_t cp;
    if ((c & 0xE0u) == 0xC0u)      { n = 2u; cp = c & 0x1Fu; }
    else if ((c & 0xF0u) == 0xE0u) { n = 3u; cp = c & 0x0Fu; }
    else if ((c & 0xF8u) == 0xF0u) { n = 4u; cp = c & 0x07u; }
    else
        return 0u;
    for (size_t i = 1u; i < n; i++)
    {
        if ((s[i] & 0xC0u) != 0x80u)
            return 0u;
        cp = (cp << 6) | (s[i] & 0x3Fu);
    }
    static const uint32_t min_cp[5] = {0u, 0u, 0x80u, 0x800u, 0x10000u};
    if (cp < min_cp[n] || cp > 0x10FFFFu || (cp >= 0xD800u && cp <= 0xDFFFu))
        return 0u;
    return n;
}

#define UTF8_REPLACEMENT "\xEF\xBF\xBD"

/* ---------------------------------------------------------------------------
 * CSV
 * ---------------------------------------------------------------------------*/

static void csv_write_text(FILE *f, const char *s)
{
    bool quote = false;
    for (const char *p = s; *p; p++)
        if (*p == ',' || *p == '"' || *p == '\n' || *p == '\r')
            quote = true;
    /* Formula injection: a spreadsheet evaluates cells starting with these. */
    bool guard = s[0] == '=' || s[0] == '+' || s[0] == '-' || s[0] == '@' ||
                 s[0] == '\t' || s[0] == '\r';
    if (quote)
        fputc('"', f);
    if (guard)
        fputc('\'', f);
    const unsigned char *p = (const unsigned char *)s;
    while (*p)
    {
        size_t n = utf8_seq_len(p);
        if (n == 0u)
        {
            fputs(UTF8_REPLACEMENT, f);
            p++;
            continue;
        }
        if (n == 1u && *p == '"')
            fputc('"', f);
        fwrite(p, 1u, n, f);
        p += n;
    }
    if (quote)
        fputc('"', f);
}

static void csv_write_value(FILE *f, const col_val_t *v)
{
    switch (v->t)
    {
    case V_NULL:  break;
    case V_STR:   csv_write_text(f, v->s); break;
    case V_INT:   fprintf(f, "%" PRId64, v->i); break;
    case V_UINT:  fprintf(f, "%" PRIu64, v->u); break;
    case V_BOOL:  fputs(v->u ? "true" : "false", f); break;
    case V_REAL1: fprintf(f, "%.1f", v->d); break;
    }
}

int device_export_csv(FILE *f, const device_record_t *recs, size_t n)
{
    if (!f || (!recs && n))
        return -1;
    for (size_t c = 0; c < COL_COUNT; c++)
        fprintf(f, "%s%s", c ? "," : "", k_cols[c].name);
    fputc('\n', f);

    col_val_t v;
    for (size_t i = 0; i < n; i++)
    {
        for (size_t c = 0; c < COL_COUNT; c++)
        {
            if (c)
                fputc(',', f);
            col_value((col_id_t)c, &recs[i], &v);
            csv_write_value(f, &v);
        }
        fputc('\n', f);
    }
    return ferror(f) ? -1 : 0;
}

/* ---------------------------------------------------------------------------
 * JSON
 * ---------------------------------------------------------------------------*/

static void json_write_string_n(FILE *f, const char *s, size_t len)
{
    fputc('"', f);
    const unsigned char *p = (const unsigned char *)s;
    const unsigned char *end = p + len;
    while (p < end && *p)
    {
        unsigned char c = *p;
        if (c < 0x80u)
        {
            switch (c)
            {
            case '"':  fputs("\\\"", f); break;
            case '\\': fputs("\\\\", f); break;
            case '\n': fputs("\\n", f); break;
            case '\r': fputs("\\r", f); break;
            case '\t': fputs("\\t", f); break;
            default:
                if (c < 0x20u || c == 0x7Fu)
                    fprintf(f, "\\u%04x", c);
                else
                    fputc(c, f);
            }
            p++;
            continue;
        }
        size_t n = utf8_seq_len(p);
        if (n == 0u || p + n > end)
        {
            fputs(UTF8_REPLACEMENT, f);
            p++;
            continue;
        }
        fwrite(p, 1u, n, f);
        p += n;
    }
    fputc('"', f);
}

static void json_write_string(FILE *f, const char *s)
{
    json_write_string_n(f, s, strlen(s));
}

/* Split a display list on ", " outside (), [] and <> (as the GUI's detail
 * pane does) and write it as a JSON array of strings. */
static void json_write_list(FILE *f, const char *s)
{
    fputc('[', f);
    int depth = 0;
    size_t start = 0u, len = strlen(s);
    bool first = true;
    for (size_t i = 0; i <= len; i++)
    {
        char c = s[i];
        bool cut = c == '\0';
        if (c == '(' || c == '[' || c == '<')
            depth++;
        else if ((c == ')' || c == ']' || c == '>') && depth > 0)
            depth--;
        else if (depth == 0 && c == ',' && s[i + 1] == ' ')
            cut = true;
        if (!cut)
            continue;
        size_t a = start, b = i;
        while (a < b && isspace((unsigned char)s[a]))
            a++;
        while (b > a && isspace((unsigned char)s[b - 1u]))
            b--;
        if (b > a)
        {
            fputs(first ? "" : ", ", f);
            json_write_string_n(f, s + a, b - a);
            first = false;
        }
        if (c == ',')
            i++; /* skip the space */
        start = i + 1u;
    }
    fputc(']', f);
}

static void json_write_value(FILE *f, const col_val_t *v, bool list)
{
    switch (v->t)
    {
    case V_NULL:  fputs("null", f); break;
    case V_STR:
        if (list)
            json_write_list(f, v->s);
        else
            json_write_string(f, v->s);
        break;
    case V_INT:   fprintf(f, "%" PRId64, v->i); break;
    case V_UINT:  fprintf(f, "%" PRIu64, v->u); break;
    case V_BOOL:  fputs(v->u ? "true" : "false", f); break;
    case V_REAL1: fprintf(f, "%.1f", v->d); break;
    }
}

static void json_write_nested(FILE *f, const device_record_t *r)
{
    const char *ind = "      ";

    /* Packet types: BR/EDR rows only. */
    fprintf(f, ",\n%s\"packet_types\": ", ind);
    if (!is_bredr(r) || r->kind == ENTITY_BREDR_DISCOVERED)
        fputs("null", f);
    else
    {
        fputc('[', f);
        for (unsigned int i = 0; i < r->pkt_type_count; i++)
        {
            const device_record_pkt_type_t *t = &r->pkt_types[i];
            fprintf(f, "%s{\"name\": ", i ? ", " : "");
            json_write_string(f, t->name);
            fprintf(f, ", \"from_central\": %" PRIu32 ", \"to_central\": %" PRIu32
                       ", \"undirected\": %lu}",
                    t->from_central, t->to_central, t->undirected);
        }
        fputc(']', f);
    }

    /* LMP feature pages with the names of their set bits. */
    fprintf(f, ",\n%s\"lmp_features\": ", ind);
    if (!r->lmp_pages_valid)
        fputs("null", f);
    else
    {
        fputc('[', f);
        bool first = true;
        for (unsigned int p = 0; p < BREDR_REMOTE_FEATURE_PAGES; p++)
        {
            if (!(r->lmp_pages_valid & (1u << p)))
                continue;
            char hex[32];
            lmp_page_hex(r, p, hex, sizeof(hex));
            fprintf(f, "%s{\"page\": %u, \"hex\": \"%s\", \"names\": [",
                    first ? "" : ", ", p, hex);
            first = false;
            bool first_name = true;
            for (unsigned int bit = 0; bit < 64u; bit++)
            {
                if (!(r->lmp_features[p][bit / 8u] & (1u << (bit % 8u))))
                    continue;
                const char *nm = bt_lmp_feature_name(p, bit);
                if (!nm)
                    continue;
                fputs(first_name ? "" : ", ", f);
                json_write_string(f, nm);
                first_name = false;
            }
            fputs("]}", f);
        }
        fputc(']', f);
    }

    /* Packets per PHY. */
    fprintf(f, ",\n%s\"phy_packets\": ", ind);
    if (is_piconet(r) && r->phy_count == 5u)
        fprintf(f, "{\"br\": %lu, \"edr_2m\": %lu, \"edr_3m\": %lu, "
                   "\"edr_unknown\": %lu, \"unclassified\": %lu}",
                r->phy_packets[0], r->phy_packets[1], r->phy_packets[2],
                r->phy_packets[3], r->phy_packets[4]);
    else if (is_le_conn(r) && r->phy_count == 4u)
        fprintf(f, "{\"le_1m\": %lu, \"le_2m\": %lu, \"le_coded_s8\": %lu, "
                   "\"le_coded_s2\": %lu}",
                r->phy_packets[0], r->phy_packets[1], r->phy_packets[2],
                r->phy_packets[3]);
    else
        fputs("null", f);

    /* AFH channel map as channel lists. */
    fprintf(f, ",\n%s\"afh_channels\": ", ind);
    if (!is_piconet(r) || !r->afh_map[0])
        fputs("null", f);
    else
    {
        static const char marks[2] = {'#', '.'};
        static const char *const keys[2] = {"used", "unused"};
        fputc('{', f);
        for (int k = 0; k < 2; k++)
        {
            fprintf(f, "%s\"%s\": [", k ? ", " : "", keys[k]);
            bool first = true;
            for (int ch = 0; ch < 79 && r->afh_map[ch]; ch++)
            {
                if (r->afh_map[ch] != marks[k])
                    continue;
                fprintf(f, "%s%d", first ? "" : ", ", ch);
                first = false;
            }
            fputc(']', f);
        }
        fputc('}', f);
    }
}

int device_export_json(FILE *f, const device_record_t *recs, size_t n,
                       const char *version, uint64_t exported_ms)
{
    if (!f || (!recs && n))
        return -1;

    col_val_t v;
    fprintf(f, "{\n  \"format\": \"%s\",\n  \"format_version\": %d,\n",
            DEVICE_EXPORT_FORMAT_NAME, DEVICE_EXPORT_FORMAT_VERSION);
    fputs("  \"supertooth_version\": ", f);
    if (version && version[0])
        json_write_string(f, version);
    else
        fputs("null", f);
    fputs(",\n  \"exported_at\": ", f);
    memset(&v, 0, sizeof(v));
    v_time(&v, exported_ms);
    json_write_value(f, &v, false);
    fprintf(f, ",\n  \"device_count\": %zu,\n  \"devices\": [", n);

    for (size_t i = 0; i < n; i++)
    {
        fprintf(f, "%s\n    {", i ? "," : "");
        bool first = true;
        for (size_t c = 0; c < COL_COUNT; c++)
        {
            if (k_cols[c].flags & COL_F_CSV_ONLY)
                continue;
            col_value((col_id_t)c, &recs[i], &v);
            fprintf(f, "%s\n      \"%s\": ", first ? "" : ",", k_cols[c].name);
            json_write_value(f, &v, (k_cols[c].flags & COL_F_LIST) != 0u);
            first = false;
        }
        json_write_nested(f, &recs[i]);
        fputs("\n    }", f);
    }
    fputs(n ? "\n  ]\n}\n" : "]\n}\n", f);
    return ferror(f) ? -1 : 0;
}

/* ---------------------------------------------------------------------------
 * Files
 * ---------------------------------------------------------------------------*/

/* ---- TXT lists ------------------------------------------------------- */

/* A BR/EDR row that names a piconet (or a discovered device) rather than a
 * member of one: its LAP/UAP are the device's own. */
static bool txt_bredr_owner(const device_record_t *r)
{
    if (!r->has_lap || r->inquiry)
        return false;
    if (r->kind == ENTITY_BREDR_CONNECTION || r->kind == ENTITY_BREDR_DISCOVERED)
        return true;
    return r->kind == ENTITY_BREDR_DEVICE && r->lt_slot == DEVICE_RECORD_LT_CENTRAL;
}

static bool txt_is_piconet_member(const device_record_t *r)
{
    return r->kind == ENTITY_BREDR_DEVICE && r->group_id != 0u &&
           r->lt_slot != DEVICE_RECORD_LT_NONE;
}

/* Values already written (linear scan: lists are device-list sized). */
typedef struct
{
    char (*vals)[DEVICE_RECORD_IDENT_LEN];
    size_t n;
} txt_seen_t;

static bool txt_seen_add(txt_seen_t *seen, const char *v)
{
    for (size_t i = 0u; i < seen->n; i++)
        if (strcmp(seen->vals[i], v) == 0)
            return false;
    snprintf(seen->vals[seen->n++], DEVICE_RECORD_IDENT_LEN, "%s", v);
    return true;
}

int device_export_txt(FILE *f, const device_record_t *recs, size_t n,
                      device_export_format_t fmt)
{
    if (fmt < DEVICE_EXPORT_TXT_IDENTIFIER || fmt > DEVICE_EXPORT_TXT_ADVA)
        return -1;
    txt_seen_t seen = { NULL, 0u };
    if (n > 0u)
    {
        seen.vals = calloc(n, sizeof(*seen.vals));
        if (!seen.vals)
            return -1;
    }

    int rc = 0;
    for (size_t i = 0u; i < n && rc == 0; i++)
    {
        const device_record_t *r = &recs[i];
        char v[DEVICE_RECORD_IDENT_LEN];
        v[0] = '\0';

        switch (fmt)
        {
        case DEVICE_EXPORT_TXT_IDENTIFIER:
            if (!txt_is_piconet_member(r) && !r->inquiry)
                snprintf(v, sizeof(v), "%s", r->identifier);
            break;
        case DEVICE_EXPORT_TXT_BDADDR:
            if (txt_bredr_owner(r) && r->uap_valid)
            {
                /* The NAP may be known on only one of a piconet's rows
                 * (its Central): take it from any row with this LAP+UAP. */
                bool nap_known = false;
                uint16_t nap = 0u;
                for (size_t j = 0u; j < n && !nap_known; j++)
                {
                    const device_record_t *o = &recs[j];
                    if (o->has_lap && o->uap_valid && o->nap_known &&
                        o->lap == r->lap && o->uap == r->uap)
                    {
                        nap_known = true;
                        nap = o->nap;
                    }
                }
                snprintf(v, sizeof(v), "%02X:%02X:%02X:%02X:%02X:%02X",
                         nap_known ? (unsigned)(nap >> 8) : 0u,
                         nap_known ? (unsigned)(nap & 0xFFu) : 0u, r->uap,
                         (unsigned)((r->lap >> 16) & 0xFFu),
                         (unsigned)((r->lap >> 8) & 0xFFu),
                         (unsigned)(r->lap & 0xFFu));
            }
            break;
        case DEVICE_EXPORT_TXT_LAP:
            if (txt_bredr_owner(r))
                snprintf(v, sizeof(v), "%02X:%02X:%02X",
                         (unsigned)((r->lap >> 16) & 0xFFu),
                         (unsigned)((r->lap >> 8) & 0xFFu),
                         (unsigned)(r->lap & 0xFFu));
            break;
        case DEVICE_EXPORT_TXT_ADVA:
            if (r->kind == ENTITY_BLE_DEVICE)
                snprintf(v, sizeof(v), "%s", r->addr);
            break;
        default:
            break;
        }

        if (v[0] && txt_seen_add(&seen, v) && fprintf(f, "%s\n", v) < 0)
            rc = -1;
    }
    free(seen.vals);
    return rc;
}

device_export_format_t device_export_format_for_path(const char *path)
{
    size_t len = path ? strlen(path) : 0u;
    if (len >= 5u && strcasecmp(path + len - 5u, ".json") == 0)
        return DEVICE_EXPORT_JSON;
    return DEVICE_EXPORT_CSV;
}

static uint64_t now_epoch_ms(void)
{
    struct timespec ts;
    if (clock_gettime(CLOCK_REALTIME, &ts) != 0)
        return 0u;
    return (uint64_t)ts.tv_sec * 1000u + (uint64_t)ts.tv_nsec / 1000000u;
}

int device_export_to_path(const char *path, device_export_format_t fmt,
                          const device_record_t *recs, size_t n,
                          const char *version, char *err, size_t errcap)
{
    char dummy[1];
    if (!err || errcap == 0u)
    {
        err = dummy;
        errcap = sizeof(dummy);
    }
    err[0] = '\0';
    if (!path || !path[0])
    {
        snprintf(err, errcap, "no file name given");
        return -1;
    }

    char tmp[4096];
    if ((size_t)snprintf(tmp, sizeof(tmp), "%s.tmp", path) >= sizeof(tmp))
    {
        snprintf(err, errcap, "file name too long");
        return -1;
    }
    FILE *f = fopen(tmp, "wb");
    if (!f)
    {
        snprintf(err, errcap, "cannot create %s: %s", tmp, strerror(errno));
        return -1;
    }

    int rc = fmt == DEVICE_EXPORT_JSON
                 ? device_export_json(f, recs, n, version, now_epoch_ms())
             : fmt == DEVICE_EXPORT_CSV ? device_export_csv(f, recs, n)
                                        : device_export_txt(f, recs, n, fmt);
    int saved = errno;
    if (fflush(f) != 0 || ferror(f))
    {
        rc = -1;
        saved = errno;
    }
    if (fclose(f) != 0 && rc == 0)
    {
        rc = -1;
        saved = errno;
    }
    if (rc != 0)
    {
        snprintf(err, errcap, "cannot write %s: %s", tmp,
                 saved ? strerror(saved) : "write error");
        unlink(tmp);
        return -1;
    }
    if (rename(tmp, path) != 0)
    {
        snprintf(err, errcap, "cannot rename %s to %s: %s", tmp, path,
                 strerror(errno));
        unlink(tmp);
        return -1;
    }
    return 0;
}

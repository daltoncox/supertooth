/**
 * @file service/device_records.c
 * @brief Registry snapshots -> device-list records (see device_records.h).
 */
#include "device_records.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "ble_display.h"
#include "bredr_codec.h"
#include "bredr_display.h"
#include "bredr_link.h"
#include "bt_assigned_numbers.h"
#include "bt_lmp.h"
#include "bt_oui.h"
#include "device_list.h"

/* First snapshot capacity per registry; doubled while any registry fills it. */
#define DEVICE_RECORDS_INITIAL_CAP 512u
#define DEVICE_RECORDS_MAX_CAP     (1u << 20)

/* See DEVICE_RECORD_NS_*: protocol namespace in the high word; 0 stays "none". */
static uint64_t record_id(unsigned int ns, uint64_t core_id)
{
    return core_id ? ((uint64_t)ns << 32) | (core_id & 0xFFFFFFFFu) : 0u;
}

static device_list_node_t record_node(const device_record_t *r)
{
    device_list_node_t n;
    memset(&n, 0, sizeof(n));
    n.kind = r->kind;
    n.id = r->id;
    n.group_id = r->group_id;
    n.lt_slot = r->lt_slot;
    n.inquiry = r->inquiry;
    n.esco = r->esco_state == BREDR_ESCO_YES;
    return n;
}

/* Type and identifier columns from the shared device-list rules; the
 * identifier drops the "├─ " / "└─ " tree glyphs members render with. */
static void derive_labels(device_record_t *r)
{
    device_list_node_t n = record_node(r);
    snprintf(r->type, sizeof(r->type), "%s", device_list_type_label(&n, r->addr_type));
    char ident[sizeof(r->identifier)];
    device_list_identifier(&n, r->addr, r->label, r->name, ident, sizeof(ident));
    const char *s = ident;
    static const char *const glyphs[] = {"├─ ", "└─ "};
    for (size_t g = 0; g < 2u; g++)
    {
        size_t len = strlen(glyphs[g]);
        if (strncmp(s, glyphs[g], len) == 0)
        {
            s += len;
            break;
        }
    }
    memmove(r->identifier, s, strlen(s) + 1u);
}

/* "<IEEE vendor> (NN:NN:UU)" for a full BD_ADDR. */
static void format_oui(device_record_t *r)
{
    uint64_t a = ((uint64_t)r->nap << 32) | ((uint64_t)r->uap << 24) | (r->lap & 0xFFFFFFu);
    const char *v = bt_oui_lookup(a);
    snprintf(r->oui, sizeof(r->oui), "%s (%02X:%02X:%02X)",
             v ? v : bt_oui_available() ? "Unregistered" : "No OUI database",
             (unsigned)(r->nap >> 8), (unsigned)(r->nap & 0xFFu), r->uap);
}

static void format_bdaddr(device_record_t *r)
{
    snprintf(r->bdaddr, sizeof(r->bdaddr), "%02X:%02X:%02X:%02X:%02X:%02X",
             (unsigned)(r->nap >> 8), (unsigned)(r->nap & 0xFFu), r->uap,
             (unsigned)((r->lap >> 16) & 0xFFu), (unsigned)((r->lap >> 8) & 0xFFu),
             (unsigned)(r->lap & 0xFFu));
}

static void format_cod(device_record_t *r, int has_cod, uint32_t cod)
{
    r->has_cod = has_cod != 0;
    r->cod = cod;
    if (has_cod)
        bt_cod_format_parts(cod, r->cod_major, sizeof(r->cod_major), r->cod_minor,
                            sizeof(r->cod_minor), r->cod_services,
                            sizeof(r->cod_services));
}

/* Non-zero header TYPE counters (BR/EDR snapshot type_counts). */
static void fill_pkt_types(device_record_t *r, const uint32_t counts[2][32], bool esco_lt)
{
    r->pkt_type_count = 0u;
    for (unsigned int k = 0; k < 32u && r->pkt_type_count < DEVICE_RECORD_PKT_TYPE_MAX; k++)
    {
        if (!counts[0][k] && !counts[1][k])
            continue;
        device_record_pkt_type_t *t = &r->pkt_types[r->pkt_type_count++];
        snprintf(t->name, sizeof(t->name), "%s", bredr_packet_key_name(k, esco_lt));
        t->from_central = counts[0][k];
        t->to_central = counts[1][k];
    }
}

static void fill_active_info(device_record_t *r, const bredr_remote_info_t *ri)
{
    static const char *const states[] = {"", "pending", "querying", "complete",
                                         "gave up"};
    r->active_state = ri->state;
    if (ri->state == BREDR_REMOTE_INFO_NONE)
        return;
    r->active_attempts = ri->attempts;
    r->active_role_switches = ri->role_switches;
    snprintf(r->active_error, sizeof(r->active_error), "%s", ri->last_error);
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
        snprintf(r->active_status, sizeof(r->active_status), "%s, %u attempt%s (%s)",
                 st, ri->attempts, ri->attempts == 1u ? "" : "s", ri->last_error);
    else
        snprintf(r->active_status, sizeof(r->active_status), "%s, %u attempt%s", st,
                 ri->attempts, ri->attempts == 1u ? "" : "s");
    if (ri->have & BREDR_REMOTE_HAVE_NAME)
        snprintf(r->name, sizeof(r->name), "%s", ri->name);
    if (ri->have & BREDR_REMOTE_HAVE_VERSION)
    {
        snprintf(r->lmp_version, sizeof(r->lmp_version), "%s (0x%x), subversion 0x%x",
                 bt_lmp_version_name(ri->lmp_version), ri->lmp_version,
                 ri->lmp_subversion);
        snprintf(r->manufacturer, sizeof(r->manufacturer), "%s (%u)",
                 bt_assigned_company_name(ri->manufacturer), ri->manufacturer);
    }
    memcpy(r->lmp_features, ri->features, sizeof(r->lmp_features));
    r->lmp_pages_valid = ri->pages_valid;
}

#define FILL_COMMON(r, snap, ns, proto_name)                                  \
    do {                                                                      \
        memset((r), 0, sizeof(*(r)));                                         \
        (r)->id = record_id((ns), (snap)->id);                                \
        (r)->kind = (snap)->kind;                                             \
        (r)->lt_slot = DEVICE_RECORD_LT_NONE;                                 \
        snprintf((r)->proto, sizeof((r)->proto), "%s", (proto_name));         \
        snprintf((r)->addr, sizeof((r)->addr), "%s", (snap)->addr_str);       \
        snprintf((r)->label, sizeof((r)->label), "%s", (snap)->label);        \
        (r)->rssi_db = (snap)->rssi_db;                                       \
        (r)->rssi_valid = (snap)->rssi_valid != 0;                            \
        (r)->first_seen_ms = (snap)->first_seen_ms;                           \
        (r)->last_seen_ms = (snap)->last_seen_ms;                             \
        (r)->total_packets = (snap)->total_packets;                           \
        (r)->packet_rate = (snap)->packet_rate;                               \
    } while (0)

typedef struct
{
    bredr_device_snapshot_t     *bd;
    bredr_connection_snapshot_t *bp;
    ble_device_snapshot_t       *ld;
    ble_connection_snapshot_t   *lp;
    bredr_discovered_snapshot_t *dd;
} snapshot_bufs_t;

static void free_bufs(snapshot_bufs_t *b)
{
    free(b->bd);
    free(b->bp);
    free(b->ld);
    free(b->lp);
    free(b->dd);
    memset(b, 0, sizeof(*b));
}

static int alloc_bufs(snapshot_bufs_t *b, size_t cap)
{
    b->bd = calloc(cap, sizeof(*b->bd));
    b->bp = calloc(cap, sizeof(*b->bp));
    b->ld = calloc(cap, sizeof(*b->ld));
    b->lp = calloc(cap, sizeof(*b->lp));
    b->dd = calloc(cap, sizeof(*b->dd));
    if (!b->bd || !b->bp || !b->ld || !b->lp || !b->dd)
    {
        free_bufs(b);
        return -1;
    }
    return 0;
}

static size_t fill_records(const snapshot_bufs_t *b, size_t nb, size_t np, size_t nl,
                           size_t nq, size_t nd, device_record_t *out)
{
    size_t n = 0u;

    for (size_t i = 0; i < nb; i++)
    {
        const bredr_device_snapshot_t *s = &b->bd[i];
        device_record_t *r = &out[n++];
        FILL_COMMON(r, s, DEVICE_RECORD_NS_BREDR, "BR/EDR");
        r->group_id = record_id(DEVICE_RECORD_NS_BREDR, s->connection_id);
        r->lt_slot = (int)s->lt_addr;
        r->has_lap = true;
        r->lap = s->lap & 0xFFFFFFu;
        r->uap = s->uap;
        r->uap_valid = s->uap_valid != 0;
        r->esco_state = s->esco_state;
        r->esco_interval_slots = s->esco_interval_slots;
        bool esco_names = s->esco_state == BREDR_ESCO_YES;
        if (s->lt_addr == BREDR_DEVICE_LT_CENTRAL)
            for (size_t j = 0; j < np; j++)
                if (b->bp[j].id == s->connection_id)
                    esco_names = b->bp[j].esco_lt_mask != 0u;
        fill_pkt_types(r, s->type_counts, esco_names);
        snprintf(r->name, sizeof(r->name), "%s", s->name);
        snprintf(r->manufacturer, sizeof(r->manufacturer), "%s", s->manufacturer);
        if (s->lt_addr == BREDR_DEVICE_LT_CENTRAL)
        {
            r->discoverable = s->discoverable != 0;
            r->local_adapter = s->local_adapter != 0;
            fill_active_info(r, &s->remote);
            snprintf(r->device_class, sizeof(r->device_class), "%s", s->device_class);
            format_cod(r, s->has_cod, s->cod);
            /* Paging needs only LAP+UAP, so 00:00 is the usable address
             * until an FHS (or a local adapter) gives the real NAP. */
            r->nap = s->nap;
            r->nap_source = s->nap_source;
            r->nap_known = s->nap_source != BREDR_NAP_UNKNOWN;
            format_bdaddr(r);
            if (r->nap_known)
                format_oui(r);
        }
    }

    for (size_t i = 0; i < np; i++)
    {
        const bredr_connection_snapshot_t *s = &b->bp[i];
        device_record_t *r = &out[n++];
        FILL_COMMON(r, s, DEVICE_RECORD_NS_BREDR, "BR/EDR");
        /* Piconet linkage: the connection owns its group. */
        r->group_id = r->id;
        r->inquiry = bredr_lap_is_inquiry(s->lap);
        r->has_lap = true;
        r->lap = s->lap & 0xFFFFFFu;
        r->uap = s->uap;
        r->uap_valid = s->uap_valid != 0;
        r->discoverable = s->discovered != 0;
        r->clk_known = s->clk_known != 0;
        r->tracking_state = s->tracking_state;
        r->hop_state = s->hop_state;
        bredr_format_clock(s, r->bredr_clock, sizeof(r->bredr_clock));
        r->clock_locked = s->clk27_valid != 0;
        r->uap_from_hop = s->uap_from_hop != 0;
        bredr_format_afh_map(s, r->afh_map, sizeof(r->afh_map));
        r->afh_used = s->afh_used;
        r->afh_unused = s->afh_unused;
        r->edr_seen = s->edr_seen != 0;
        r->phy_count = 5u;
        memcpy(r->phy_packets, s->phy_packets, sizeof(s->phy_packets));
        bredr_format_phy_mix(s, r->phy_mix, sizeof(r->phy_mix));
        /* Basic-rate 0x7 reads EV3 once an LT_ADDR is known to be eSCO (SCO
         * HV3 and eSCO EV3 in one piconet at once is not expected). */
        fill_pkt_types(r, s->type_counts, s->esco_lt_mask != 0u);
        if (s->unidentified_pkts > 0u && r->pkt_type_count < DEVICE_RECORD_PKT_TYPE_MAX)
        {
            device_record_pkt_type_t *t = &r->pkt_types[r->pkt_type_count++];
            snprintf(t->name, sizeof(t->name), "%s", DEVICE_RECORD_PKT_UNIDENTIFIED);
            t->undirected = s->unidentified_pkts;
        }
    }

    for (size_t i = 0; i < nl; i++)
    {
        const ble_device_snapshot_t *s = &b->ld[i];
        device_record_t *r = &out[n++];
        FILL_COMMON(r, s, DEVICE_RECORD_NS_LE, "LE");
        snprintf(r->addr_type, sizeof(r->addr_type), "%s", s->addr_type);
        snprintf(r->name, sizeof(r->name), "%s", s->name);
        snprintf(r->manufacturer, sizeof(r->manufacturer), "%s", s->manufacturer);
        snprintf(r->services, sizeof(r->services), "%s", s->services);
        snprintf(r->appearance, sizeof(r->appearance), "%s", s->appearance);
        snprintf(r->flags, sizeof(r->flags), "%s", s->flags);
        snprintf(r->device_class, sizeof(r->device_class), "%s", s->device_class);
        format_cod(r, s->has_cod, s->cod);
        r->tx_power = s->tx_power;
        r->tx_power_valid = s->tx_power_valid != 0;
    }

    for (size_t i = 0; i < nq; i++)
    {
        const ble_connection_snapshot_t *s = &b->lp[i];
        device_record_t *r = &out[n++];
        FILL_COMMON(r, s, DEVICE_RECORD_NS_LE, "LE");
        r->access_address = s->access_address;
        r->crc_init = s->crc_init;
        r->crc_init_confirmed = s->crc_init_confirmed != 0;
        r->crc_init_candidates = s->candidate_count;
        r->le_central_id = record_id(DEVICE_RECORD_NS_LE, s->device_id_central);
        r->le_peripheral_id = record_id(DEVICE_RECORD_NS_LE, s->device_id_peripheral);
        r->phy_count = 4u;
        memcpy(r->phy_packets, s->phy_packets, sizeof(s->phy_packets));
        ble_format_phy_mix(s->phy_packets, r->phy_mix, sizeof(r->phy_mix));
    }

    for (size_t i = 0; i < nd; i++)
    {
        const bredr_discovered_snapshot_t *s = &b->dd[i];
        device_record_t *r = &out[n++];
        FILL_COMMON(r, s, DEVICE_RECORD_NS_BREDR, "BR/EDR");
        r->has_lap = true;
        r->lap = s->lap & 0xFFFFFFu;
        r->uap = s->uap;
        r->uap_valid = true;
        r->nap = s->nap;
        r->nap_known = true;
        r->nap_source = BREDR_NAP_INQUIRY;
        snprintf(r->bdaddr, sizeof(r->bdaddr), "%s", s->addr_str);
        format_oui(r);
        snprintf(r->name, sizeof(r->name), "%s", s->name);
        snprintf(r->manufacturer, sizeof(r->manufacturer), "%s", s->manufacturer);
        snprintf(r->device_class, sizeof(r->device_class), "%s", s->device_class);
        format_cod(r, s->has_cod, s->cod);
        r->tx_power = s->tx_power;
        r->tx_power_valid = s->tx_power_valid != 0;
        r->discoverable = true;
        fill_active_info(r, &s->remote);
    }

    for (size_t i = 0; i < n; i++)
        derive_labels(&out[i]);
    return n;
}

device_record_t *device_records_snapshot(const session_t *session, size_t *count)
{
    if (count)
        *count = 0u;
    if (!session || !count)
        return NULL;

    for (size_t cap = DEVICE_RECORDS_INITIAL_CAP; cap <= DEVICE_RECORDS_MAX_CAP; cap *= 2u)
    {
        snapshot_bufs_t b;
        memset(&b, 0, sizeof(b));
        if (alloc_bufs(&b, cap) != 0)
            return NULL;

        size_t nb = session_get_bredr_devices(session, b.bd, cap);
        size_t np = session_get_bredr_connections(session, b.bp, cap);
        size_t nl = session_get_ble_devices(session, b.ld, cap);
        size_t nq = session_get_ble_connections(session, b.lp, cap);
        size_t nd = session_get_bredr_discovered(session, b.dd, cap);
        /* A full buffer may have cut rows off: retry with more room. */
        bool full = nb == cap || np == cap || nl == cap || nq == cap || nd == cap;
        if (full && cap < DEVICE_RECORDS_MAX_CAP)
        {
            free_bufs(&b);
            continue;
        }

        size_t total = nb + np + nl + nq + nd;
        device_record_t *out = NULL;
        if (total > 0u)
        {
            out = calloc(total, sizeof(*out));
            if (out)
            {
                *count = fill_records(&b, nb, np, nl, nq, nd, out);
                device_records_sort(out, *count);
            }
        }
        free_bufs(&b);
        return out;
    }
    return NULL;
}

/* Device-list Identifier order (ascending), as the CLI device table and the
 * GUI's default sort: protocol, BR/EDR piconets contiguous (connection,
 * Central, LT_ADDR n) ordered by LAP, then type and identifier. */
static int cmp_display(const void *pa, const void *pb)
{
    const device_record_t *a = (const device_record_t *)pa;
    const device_record_t *b = (const device_record_t *)pb;
    int t = strcmp(a->proto, b->proto);
    if (t != 0)
        return t;
    if (strcmp(a->proto, "BR/EDR") == 0)
    {
        device_list_node_t na = record_node(a);
        device_list_node_t nb = record_node(b);
        int ga = device_list_is_piconet_connection(&na) || device_list_is_piconet_member(&na);
        int gb = device_list_is_piconet_connection(&nb) || device_list_is_piconet_member(&nb);
        if (ga && gb)
        {
            if (a->group_id != b->group_id)
            {
                size_t al = strlen(a->addr), bl = strlen(b->addr);
                const char *ak = al >= 6u ? a->addr + al - 6u : a->addr;
                const char *bk = bl >= 6u ? b->addr + bl - 6u : b->addr;
                t = strcmp(ak, bk);
                if (t != 0)
                    return t;
                return a->group_id < b->group_id ? -1 : 1;
            }
            int ra = device_list_tree_rank(&na);
            int rb = device_list_tree_rank(&nb);
            if (ra != rb)
                return ra - rb;
            if (a->lt_slot != b->lt_slot)
                return a->lt_slot - b->lt_slot;
            t = strcmp(a->addr, b->addr);
            if (t != 0)
                return t;
            return strcmp(a->label, b->label);
        }
        if (ga != gb)
            return ga ? -1 : 1;
    }
    t = strcmp(a->type, b->type);
    if (t != 0)
        return t;
    t = strcmp(a->identifier, b->identifier);
    if (t != 0)
        return t;
    return a->id < b->id ? -1 : a->id > b->id ? 1 : 0;
}

void device_records_sort(device_record_t *recs, size_t n)
{
    if (recs && n > 1u)
        qsort(recs, n, sizeof(*recs), cmp_display);
}

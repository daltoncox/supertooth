/**
 * @file app_device_view.c
 * @brief Live 1 Hz device/connection table for the CLI `-v devices` mode.
 *
 * Polls the core's protocol-agnostic device/connection snapshots (the same
 * source the GUI's DeviceListView uses) and renders a table whose columns and
 * row derivation mirror the GUI exactly: RSSI, Protocol, Type, Identifier,
 * First Seen, Last Seen, Packet Rate (from the core: packets in the last
 * complete second).
 *
 * On a TTY the table is redrawn in place (cursor-up + clear of only the table
 * region) so it stays put on screen; when stdout is piped the table is
 * appended each second (with a timestamp) so logs capture every snapshot.
 */
#include "app_device_view.h"

#include <pthread.h>
#include <stdatomic.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

#include "app_common.h"
#include "bredr_codec.h"
#include "bredr_link.h"
#include "bredr_display.h"
#include "device_list.h"
#include "device_models.h"
#include "session.h"

/* Capacity for a single poll's merged entity list. */
#define DEV_VIEW_MAX_ENTITIES 2048u

/* One merged, display-ready entity row. */
typedef struct
{
    char    proto[8];                       /* "BR/EDR" / "LE" */
    char    addr[DEVICE_ADDR_STR_MAX];
    char    device[DEVICE_LABEL_MAX];       /* core label (Central/LT_ADDR N/...) */
    char    addr_type[DEVICE_ADDRTYPE_MAX];
    char    name[DEVICE_NAME_MAX];
    char    manufacturer[DEVICE_MANUF_MAX];
    char    appearance[DEVICE_APPEARANCE_MAX];
    char    flags[DEVICE_FLAGS_MAX];
    char    device_class[DEVICE_COD_MAX];
    device_list_node_t node; /* kind, id, piconet linkage, tree flags */
    float   rssi_db;
    int     rssi_valid;
    uint64_t first_seen_ms;
    uint64_t last_seen_ms;
    unsigned long total_packets;
    unsigned int  packet_rate;
    char    clock[16];                      /* BR/EDR piconet: full clock */
    char    afh[16];                        /* BR/EDR piconet: AFH channels */
    bool    discoverable;                   /* BR/EDR Central answered an inquiry */
    char    type[32];                       /* derived Type column */
    char    identifier[96];                 /* derived Identifier column */
} dev_entity_t;

struct app_device_view
{
    session_t  *session;
    pthread_t   thread;
    _Atomic int stop;
    int         is_tty;
    bool        piconet_columns; /* Clock / AFH columns (bredr mode) */
    size_t      prev_lines;   /* lines the last table occupied (TTY redraw) */
};

/* ---------------------------------------------------------------------------
 * Formatting helpers (mirror DeviceListModel QML formatting)
 * ---------------------------------------------------------------------------*/

/* Type and Identifier columns plus the BR/EDR piconet tree come from the
 * shared device_list rules (the GUI's DeviceListModel uses the same). */
static void derive_labels(dev_entity_t *e)
{
    snprintf(e->type, sizeof(e->type), "%s",
             device_list_type_label(&e->node, e->addr_type));
    device_list_identifier(&e->node, e->addr, e->device, e->name,
                           e->identifier, sizeof(e->identifier));
    if (e->discoverable)
    {
        size_t len = strlen(e->identifier);
        snprintf(e->identifier + len, sizeof(e->identifier) - len, " [disc]");
    }
}

static void fmt_rssi(int valid, float db, char *out, size_t n)
{
    if (!valid) { snprintf(out, n, "--"); return; }
    snprintf(out, n, "%.1f", (double)db);
}

static void fmt_ts(uint64_t ms, char *out, size_t n)
{
    if (ms == 0u) { snprintf(out, n, "--"); return; }
    time_t sec = (time_t)(ms / 1000u);
    struct tm tmv;
    localtime_r(&sec, &tmv);
    int tenth = (int)((ms % 1000u) / 100u);
    snprintf(out, n, "%02d:%02d:%02d.%d",
             tmv.tm_hour, tmv.tm_min, tmv.tm_sec, tenth);
}

static void fmt_now(char *out, size_t n)
{
    time_t now = time(NULL);
    struct tm tmv;
    localtime_r(&now, &tmv);
    snprintf(out, n, "%02d:%02d:%02d", tmv.tm_hour, tmv.tm_min, tmv.tm_sec);
}

static int cmp_identifier(const void *a, const void *b)
{
    const dev_entity_t *ea = (const dev_entity_t *)a;
    const dev_entity_t *eb = (const dev_entity_t *)b;
    int t = strcmp(ea->proto, eb->proto);
    if (t != 0)
        return t;
    /* BR/EDR piconets stay contiguous: connection first, then Central,
     * then LT_ADDR numeric. Grouped rows sort before ungrouped BR/EDR
     * singletons so a group is never split. */
    if (strcmp(ea->proto, "BR/EDR") == 0)
    {
        int ga = device_list_is_piconet_connection(&ea->node) ||
                 device_list_is_piconet_member(&ea->node);
        int gb = device_list_is_piconet_connection(&eb->node) ||
                 device_list_is_piconet_member(&eb->node);
        if (ga && gb)
        {
            /* Group by stable piconet linkage, not the address string:
             * member rows force the UAP to known while the connection
             * shows 0x?? until UAP recovery. Piconets order by LAP (addr
             * suffix); the numeric group_id only breaks LAP ties. Parent
             * always first; only piconet-to-piconet order is directional
             * (CLI is ascending-only). Final tie-breaks use raw fields,
             * never the ├─/└─ prefixed identifier (assigned post-sort). */
            if (ea->node.group_id != eb->node.group_id)
            {
                const char *as = ea->addr;
                const char *bs = eb->addr;
                size_t al = strlen(as), bl = strlen(bs);
                const char *ak = (al >= 6u) ? as + al - 6u : as;
                const char *bk = (bl >= 6u) ? bs + bl - 6u : bs;
                int lt = strcmp(ak, bk);
                if (lt != 0)
                    return lt;
                return (ea->node.group_id < eb->node.group_id) ? -1 : 1;
            }
            int ra = device_list_tree_rank(&ea->node);
            int rb = device_list_tree_rank(&eb->node);
            if (ra != rb)
                return ra - rb;
            if (ea->node.lt_slot != eb->node.lt_slot)
                return ea->node.lt_slot - eb->node.lt_slot;
            t = strcmp(ea->addr, eb->addr);
            if (t != 0)
                return t;
            return strcmp(ea->device, eb->device);
        }
        if (ga != gb)
            return ga ? -1 : 1;
    }
    t = strcmp(ea->type, eb->type);
    if (t != 0)
        return t;
    return strcmp(ea->identifier, eb->identifier);
}

/* ---------------------------------------------------------------------------
 * Poll + render
 * ---------------------------------------------------------------------------*/

/* Pull all four entity lists from the core and merge into @p out (cap
 * DEV_VIEW_MAX_ENTITIES). Returns the merged count. */
static size_t collect(app_device_view_t *v, dev_entity_t *out)
{
    const size_t cap = DEV_VIEW_MAX_ENTITIES;
    bredr_device_snapshot_t     *bd = calloc(cap, sizeof(*bd));
    bredr_connection_snapshot_t *bp = calloc(cap, sizeof(*bp));
    ble_device_snapshot_t       *ld = calloc(cap, sizeof(*ld));
    ble_connection_snapshot_t   *lp = calloc(cap, sizeof(*lp));
    bredr_discovered_snapshot_t *dd = calloc(cap, sizeof(*dd));
    if (!bd || !bp || !ld || !lp || !dd)
    {
        free(bd); free(bp); free(ld); free(lp); free(dd);
        return 0u;
    }

    size_t nb = session_get_bredr_devices(v->session, bd, cap);
    size_t np = session_get_bredr_connections(v->session, bp, cap);
    size_t nl = session_get_ble_devices(v->session, ld, cap);
    size_t nq = session_get_ble_connections(v->session, lp, cap);
    size_t nd = session_get_bredr_discovered(v->session, dd, cap);

    size_t n = 0u;

    for (size_t i = 0; i < nb && n < cap; i++)
    {
        dev_entity_t *e = &out[n++];
        memset(e, 0, sizeof(*e));
        e->node.id = bd[i].id; e->node.kind = bd[i].kind;
        snprintf(e->proto, sizeof(e->proto), "BR/EDR");
        snprintf(e->addr, sizeof(e->addr), "%s", bd[i].addr_str);
        snprintf(e->device, sizeof(e->device), "%s", bd[i].label);
        /* Device snapshots always belong to a live connection (ids >= 1). */
        e->node.group_id = bd[i].connection_id;
        e->node.lt_slot = (int)bd[i].lt_addr;
        e->node.esco = bd[i].esco_state == BREDR_ESCO_YES;
        e->discoverable = bd[i].discoverable != 0;
        snprintf(e->name, sizeof(e->name), "%s", bd[i].name);
        snprintf(e->manufacturer, sizeof(e->manufacturer), "%s", bd[i].manufacturer);
        e->rssi_valid = bd[i].rssi_valid; e->rssi_db = bd[i].rssi_db;
        e->first_seen_ms = bd[i].first_seen_ms;
        e->last_seen_ms = bd[i].last_seen_ms;
        e->total_packets = bd[i].total_packets;
        e->packet_rate = bd[i].packet_rate;
    }
    for (size_t i = 0; i < np && n < cap; i++)
    {
        dev_entity_t *e = &out[n++];
        memset(e, 0, sizeof(*e));
        e->node.id = bp[i].id; e->node.kind = bp[i].kind;
        e->node.inquiry = bredr_lap_is_inquiry(bp[i].lap);
        snprintf(e->proto, sizeof(e->proto), "BR/EDR");
        snprintf(e->addr, sizeof(e->addr), "%s", bp[i].addr_str);
        snprintf(e->device, sizeof(e->device), "%s", bp[i].label);
        e->node.group_id = bp[i].id;
        e->node.lt_slot = DEVICE_LIST_LT_NONE;
        if (!e->node.inquiry)
        {
            bredr_format_clock(&bp[i], e->clock, sizeof(e->clock));
            if (bp[i].clk27_valid)
                snprintf(e->afh, sizeof(e->afh), "%d/79", bp[i].afh_used);
        }
        e->rssi_valid = bp[i].rssi_valid; e->rssi_db = bp[i].rssi_db;
        e->first_seen_ms = bp[i].first_seen_ms;
        e->last_seen_ms = bp[i].last_seen_ms;
        e->total_packets = bp[i].total_packets;
        e->packet_rate = bp[i].packet_rate;
    }
    for (size_t i = 0; i < nl && n < cap; i++)
    {
        dev_entity_t *e = &out[n++];
        memset(e, 0, sizeof(*e));
        e->node.id = ld[i].id; e->node.kind = ld[i].kind;
        snprintf(e->proto, sizeof(e->proto), "LE");
        e->node.lt_slot = DEVICE_LIST_LT_NONE; /* no piconet (group_id 0) */
        snprintf(e->addr, sizeof(e->addr), "%s", ld[i].addr_str);
        snprintf(e->device, sizeof(e->device), "%s", ld[i].label);
        snprintf(e->addr_type, sizeof(e->addr_type), "%s", ld[i].addr_type);
        snprintf(e->name, sizeof(e->name), "%s", ld[i].name);
        snprintf(e->manufacturer, sizeof(e->manufacturer), "%s", ld[i].manufacturer);
        snprintf(e->appearance, sizeof(e->appearance), "%s", ld[i].appearance);
        snprintf(e->flags, sizeof(e->flags), "%s", ld[i].flags);
        snprintf(e->device_class, sizeof(e->device_class), "%s", ld[i].device_class);
        e->rssi_valid = ld[i].rssi_valid; e->rssi_db = ld[i].rssi_db;
        e->first_seen_ms = ld[i].first_seen_ms;
        e->last_seen_ms = ld[i].last_seen_ms;
        e->total_packets = ld[i].total_packets;
        e->packet_rate = ld[i].packet_rate;
    }
    for (size_t i = 0; i < nq && n < cap; i++)
    {
        dev_entity_t *e = &out[n++];
        memset(e, 0, sizeof(*e));
        e->node.id = lp[i].id; e->node.kind = lp[i].kind;
        snprintf(e->proto, sizeof(e->proto), "LE");
        e->node.lt_slot = DEVICE_LIST_LT_NONE; /* no piconet (group_id 0) */
        snprintf(e->addr, sizeof(e->addr), "%s", lp[i].addr_str);
        snprintf(e->device, sizeof(e->device), "%s", lp[i].label);
        e->rssi_valid = lp[i].rssi_valid; e->rssi_db = lp[i].rssi_db;
        e->first_seen_ms = lp[i].first_seen_ms;
        e->last_seen_ms = lp[i].last_seen_ms;
        e->total_packets = lp[i].total_packets;
        e->packet_rate = lp[i].packet_rate;
    }

    for (size_t i = 0; i < nd && n < cap; i++)
    {
        dev_entity_t *e = &out[n++];
        memset(e, 0, sizeof(*e));
        e->node.id = dd[i].id; e->node.kind = dd[i].kind;
        snprintf(e->proto, sizeof(e->proto), "BR/EDR");
        e->node.lt_slot = DEVICE_LIST_LT_NONE; /* in no piconet */
        snprintf(e->addr, sizeof(e->addr), "%s", dd[i].addr_str);
        snprintf(e->device, sizeof(e->device), "%s", dd[i].label);
        snprintf(e->name, sizeof(e->name), "%s", dd[i].name);
        snprintf(e->manufacturer, sizeof(e->manufacturer), "%s", dd[i].manufacturer);
        snprintf(e->device_class, sizeof(e->device_class), "%s", dd[i].device_class);
        e->rssi_valid = dd[i].rssi_valid; e->rssi_db = dd[i].rssi_db;
        e->first_seen_ms = dd[i].first_seen_ms;
        e->last_seen_ms = dd[i].last_seen_ms;
        e->total_packets = dd[i].total_packets;
        e->packet_rate = dd[i].packet_rate;
    }

    /* Provisional identifiers (tree tails all ├─) for sorting; the comparator
     * orders grouped rows by linkage, never by these prefixes. */
    for (size_t i = 0; i < n; i++)
        derive_labels(&out[i]);

    free(bd); free(bp); free(ld); free(lp); free(dd);
    return n;
}

/* Assign the piconet tree flags in display order and re-derive the
 * identifiers (members get their final ├─/└─ tails). */
static void relabel_tree_prefixes(dev_entity_t *e, size_t n)
{
    device_list_node_t **nodes = malloc(n * sizeof(*nodes));
    if (!nodes)
        return;
    for (size_t i = 0; i < n; i++)
        nodes[i] = &e[i].node;
    device_list_assign_tree_flags(nodes, n);
    free(nodes);
    for (size_t i = 0; i < n; i++)
        if (device_list_is_piconet_member(&e[i].node))
            derive_labels(&e[i]);
}

/* Display-cell width of a UTF-8 string: continuation bytes (10xxxxxx) occupy
 * no terminal cells, so subtract them from the byte length. Covers the tree
 * glyphs (├ U+251C, └ U+2514, ─ U+2500, all 3-byte). */
static size_t disp_width(const char *s)
{
    size_t cells = 0u;
    for (const unsigned char *p = (const unsigned char *)s; *p; p++)
        if ((*p & 0xC0u) != 0x80u)
            cells++;
    return cells;
}

/* Copy @p src into @p dst padded with spaces to @p width display cells. */
static void pad_cell(const char *src, char *dst, size_t dstn, size_t width)
{
    size_t w = disp_width(src);
    snprintf(dst, dstn, "%s", src ? src : "");
    if (w >= width)
        return;
    size_t have = strlen(dst);
    size_t pad = width - w;
    if (have + pad + 1u > dstn)
        pad = dstn - have - 1u;
    memset(dst + have, ' ', pad);
    dst[have + pad] = '\0';
}

#define DEV_VIEW_IDENT_WIDTH 26u

/* Print the table; returns the number of lines emitted (for TTY redraw). */
static size_t print_table(app_device_view_t *v, dev_entity_t *e, size_t n)
{
    size_t lines = 0u;

    printf("%-8s %-7s %-13s %-26s %-12s %-12s %-8s %-9s",
           "RSSI", "Proto", "Type", "Identifier", "First", "Last", "Pkts", "Pkts/s");
    if (v->piconet_columns)
        printf(" %-10s %-6s", "Clock", "AFH");
    printf("\n");
    lines++;
    printf("-------- ------- ------------- -------------------------- ------------ ------------ -------- ---------%s\n",
           v->piconet_columns ? " ---------- ------" : "");
    lines++;

    for (size_t i = 0; i < n; i++)
    {
        char rssi[16], first[16], last[16], idisp[40];
        fmt_rssi(e[i].rssi_valid, e[i].rssi_db, rssi, sizeof(rssi));
        fmt_ts(e[i].first_seen_ms, first, sizeof(first));
        fmt_ts(e[i].last_seen_ms, last, sizeof(last));
        pad_cell(e[i].identifier, idisp, sizeof(idisp), DEV_VIEW_IDENT_WIDTH);
        printf("%-8s %-7s %-13s %s %-12s %-12s %-8lu %-9u",
               rssi, e[i].proto, e[i].type, idisp, first, last,
               e[i].total_packets, e[i].packet_rate);
        if (v->piconet_columns)
            printf(" %-10s %-6s", e[i].clock, e[i].afh);
        printf("\n");
        lines++;
    }
    if (n == 0u)
    {
        printf("(no devices — waiting for traffic)\n");
        lines++;
    }
    return lines;
}

static void dev_view_tick(app_device_view_t *v)
{
    dev_entity_t *ents = calloc(DEV_VIEW_MAX_ENTITIES, sizeof(*ents));
    if (!ents)
        return;

    size_t n = collect(v, ents);
    qsort(ents, n, sizeof(*ents), cmp_identifier);
    relabel_tree_prefixes(ents, n);

    app_output_lock();
    if (v->is_tty)
    {
        if (v->prev_lines > 0u)
        {
            printf("\033[%zuA", v->prev_lines);
            for (size_t i = 0; i < v->prev_lines; i++)
                printf("\033[K\n");
            printf("\033[%zuA", v->prev_lines);
        }
        v->prev_lines = print_table(v, ents, n);
    }
    else
    {
        char ts[32];
        fmt_now(ts, sizeof(ts));
        printf("\n=== %s ===\n", ts);
        print_table(v, ents, n);
    }
    fflush(stdout);
    app_output_unlock();

    free(ents);
}

static void *dev_view_thread(void *arg)
{
    app_device_view_t *v = (app_device_view_t *)arg;

    app_output_lock();
    if (v->is_tty)
        printf("Device list (updates every 1s) — Ctrl+C to stop.\n");
    app_output_unlock();

    while (!atomic_load(&v->stop))
    {
        dev_view_tick(v);
        /* Sleep ~1s in 100ms slices so a stop is honored promptly. */
        for (int i = 0; i < 10 && !atomic_load(&v->stop); i++)
            usleep(100000);
    }
    return NULL;
}

app_device_view_t *app_device_view_start(session_t *session, bool piconet_columns)
{
    if (!session)
        return NULL;

    app_device_view_t *v = calloc(1, sizeof(*v));
    if (!v)
        return NULL;

    v->session = session;
    v->piconet_columns = piconet_columns;
    atomic_store(&v->stop, 0);
    v->is_tty = isatty(fileno(stdout));
    v->prev_lines = 0u;

    if (pthread_create(&v->thread, NULL, dev_view_thread, v) != 0)
    {
        free(v);
        return NULL;
    }
    return v;
}

void app_device_view_stop(app_device_view_t *view)
{
    if (!view)
        return;

    atomic_store(&view->stop, 1);
    pthread_join(view->thread, NULL);

    if (view->is_tty && view->prev_lines > 0u)
    {
        /* Drop the cursor below the final table so the session summary
         * that follows prints on its own line. */
        printf("\033[%zuB\n", view->prev_lines);
        fflush(stdout);
    }

    free(view);
}

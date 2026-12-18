/**
 * @file bredr_registry.c
 * @brief BR/EDR registry (see bredr_registry.h).
 */

#include "bredr_registry.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#include "bredr_clock_recovery.h"
#include "bt_assigned_numbers.h"
#include "bredr_codec.h"
#include "bredr_fhs.h"
#include "bt_lmp.h"
#include "time_util.h"

#define BREDR_REGISTRY_DEFAULT_IDLE_RESET_CLKN 16384u

/* The lock guards mutable state behind const getters. */
#define LOCK(r) pthread_mutex_lock((pthread_mutex_t *)&(r)->lock)
#define UNLOCK(r) pthread_mutex_unlock((pthread_mutex_t *)&(r)->lock)

/* Wall-clock ms of a link slot-clock timestamp (625 us per tick). */
static uint64_t clk_to_ms(const bredr_registry_t *r, uint32_t clk)
{
    if (!r->has_epoch_base)
        return 0u;
    int32_t d = (int32_t)(clk - r->clk_base_1600);
    return r->epoch_base_ms + (uint64_t)((int64_t)d * 625 / 1000);
}

/* Current second on the links' slot clock, for packet rates. */
static uint64_t now_sec(const bredr_registry_t *r)
{
    return r->latest_rx_clk / BREDR_SLOT_CLOCK_HZ;
}

/* ---------------------------------------------------------------------------
 * Lifecycle
 * ---------------------------------------------------------------------------*/

void bredr_registry_init(bredr_registry_t *r, const bredr_registry_config_t *cfg)
{
    if (!r)
        return;
    memset(r, 0, sizeof(*r));
    if (cfg)
        r->cfg = *cfg;
    else
        r->cfg.idle_reset_clkn = BREDR_REGISTRY_DEFAULT_IDLE_RESET_CLKN;
    if (r->cfg.promote_threshold == 0u)
        r->cfg.promote_threshold = 1u;
    r->next_id = 1u;
    memset(r->visible, 1, sizeof(r->visible));
    registry_pending_init(&r->pending, BREDR_REGISTRY_PENDING_CAP);
    pthread_mutex_init(&r->lock, NULL);
}

static double mono_ms(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (double)ts.tv_sec * 1e3 + (double)ts.tv_nsec / 1e6;
}

/* ---------------------------------------------------------------------------
 * Hop solver
 * ---------------------------------------------------------------------------*/

static bredr_connection_t *conn_find(const bredr_registry_t *r, uint32_t lap);
static bredr_discovered_entry_t *disc_find(const bredr_registry_t *r, uint32_t lap,
                                           uint8_t uap);
static const bredr_discovered_entry_t *disc_find_lap(const bredr_registry_t *r,
                                                     uint32_t lap);

/* Solve windows off the ingest path; results are applied under the lock and
 * dropped by the link if it moved on meanwhile (hop_gen). */
static void *hop_thread_main(void *arg)
{
    bredr_registry_t *r = (bredr_registry_t *)arg;
    uint32_t *scratch = (uint32_t *)malloc(sizeof(uint32_t) * BREDR_HOP_SCRATCH);
    bredr_hop_job_t job;
    LOCK(r);
    while (!r->hop_stop)
    {
        if (r->hop_count == 0u)
        {
            pthread_cond_wait(&r->hop_cond, &r->lock);
            continue;
        }
        job = r->hop_queue[r->hop_head];
        r->hop_head = (r->hop_head + 1u) % BREDR_REGISTRY_HOP_QUEUE;
        r->hop_count--;
        UNLOCK(r);
        double t0 = mono_ms();
        if (scratch)
            bredr_hop_run_job(&job, scratch);
        double dt = mono_ms() - t0;
        LOCK(r);
        r->hop_jobs++;
        r->hop_solve_ms += dt;
        bredr_connection_t *c = conn_find(r, job.lap);
        if (c && scratch)
            bredr_link_hop_apply(c->link, &job);
        else if (c)
            c->link->hop_job_pending = 0;
    }
    UNLOCK(r);
    free(scratch);
    return NULL;
}

/* Hand @p c's next full window to the solver (caller holds the lock). */
static void hop_dispatch(bredr_registry_t *r, bredr_connection_t *c)
{
    if (r->cfg.hop_solver == BREDR_HOP_SOLVER_OFF || c->link->hop_disabled)
        return;
    bredr_hop_job_t job;
    if (!bredr_link_hop_take_job(c->link, &job))
        return;

    if (r->cfg.hop_solver == BREDR_HOP_SOLVER_INLINE)
    {
        if (!r->hop_scratch)
            r->hop_scratch = (uint32_t *)malloc(sizeof(uint32_t) * BREDR_HOP_SCRATCH);
        if (!r->hop_scratch)
        {
            c->link->hop_job_pending = 0;
            return;
        }
        double t0 = mono_ms();
        bredr_hop_run_job(&job, r->hop_scratch);
        r->hop_solve_ms += mono_ms() - t0;
        r->hop_jobs++;
        bredr_link_hop_apply(c->link, &job);
        return;
    }

    if (!r->hop_queue)
        r->hop_queue = (bredr_hop_job_t *)calloc(BREDR_REGISTRY_HOP_QUEUE,
                                                 sizeof(bredr_hop_job_t));
    if (r->hop_queue && !r->hop_thread_started)
    {
        pthread_cond_init(&r->hop_cond, NULL);
        r->hop_thread_started =
            pthread_create(&r->hop_thread, NULL, hop_thread_main, r) == 0;
        if (!r->hop_thread_started)
            pthread_cond_destroy(&r->hop_cond);
    }
    if (!r->hop_queue || !r->hop_thread_started ||
        r->hop_count == BREDR_REGISTRY_HOP_QUEUE)
    {
        c->link->hop_job_pending = 0; /* drop this window */
        return;
    }
    r->hop_queue[(r->hop_head + r->hop_count) % BREDR_REGISTRY_HOP_QUEUE] = job;
    r->hop_count++;
    pthread_cond_signal(&r->hop_cond);
}

void bredr_registry_set_visible_channels(bredr_registry_t *r,
                                         const uint16_t *channels, size_t n)
{
    if (!r)
        return;
    LOCK(r);
    memset(r->visible, 0, sizeof(r->visible));
    for (size_t i = 0; channels && i < n; i++)
        if (channels[i] < BREDR_HOP_CHANNELS)
            r->visible[channels[i]] = 1u;
    UNLOCK(r);
}

void bredr_registry_set_hop_solver(bredr_registry_t *r, bredr_hop_solver_t solver)
{
    if (!r)
        return;
    LOCK(r);
    r->cfg.hop_solver = solver;
    UNLOCK(r);
}

void bredr_registry_hop_stats(const bredr_registry_t *r, unsigned long *jobs,
                              double *ms)
{
    if (!r)
        return;
    LOCK(r);
    if (jobs)
        *jobs = r->hop_jobs;
    if (ms)
        *ms = r->hop_solve_ms;
    UNLOCK(r);
}

void bredr_registry_free(bredr_registry_t *r)
{
    if (!r)
        return;
    if (r->hop_thread_started)
    {
        LOCK(r);
        r->hop_stop = 1;
        pthread_cond_signal(&r->hop_cond);
        UNLOCK(r);
        pthread_join(r->hop_thread, NULL);
        pthread_cond_destroy(&r->hop_cond);
    }
    free(r->hop_queue);
    free(r->hop_scratch);
    for (size_t i = 0; i < r->conns_count; i++)
        free(r->conns[i].link);
    free(r->conns);
    free(r->devices);
    free(r->discovered);
    pthread_mutex_destroy(&r->lock);
    memset(r, 0, sizeof(*r));
}

/* ---------------------------------------------------------------------------
 * Tables (caller holds the lock)
 * ---------------------------------------------------------------------------*/

static bredr_connection_t *conn_find(const bredr_registry_t *r, uint32_t lap)
{
    for (size_t i = 0; i < r->conns_count; i++)
        if (r->conns[i].link->lap == lap)
            return &r->conns[i];
    return NULL;
}

static const bredr_connection_t *conn_by_id(const bredr_registry_t *r, uint64_t id)
{
    for (size_t i = 0; i < r->conns_count; i++)
        if (r->conns[i].connection_id == id)
            return &r->conns[i];
    return NULL;
}

static int local_find(const bredr_registry_t *r, uint32_t lap)
{
    for (size_t i = 0; i < r->local_count; i++)
        if (r->local[i].lap == lap)
            return (int)i;
    return -1;
}

/* Our own adapter's piconet: never hop-solve it. Its clock is our
 * controller's, so solving it only costs CPU (and it would show as
 * "solving" for as long as the adapter is paging). */
static void apply_local_hop_policy(bredr_connection_t *c)
{
    int local = c->local_idx >= 0;
    if (local && !c->link->hop_disabled)
        bredr_link_hop_reset(c->link);
    c->link->hop_disabled = local;
}

/* Ground-truth UAP for @p lap: a local adapter's, else a confirmed one. */
static int known_uap_for(const bredr_registry_t *r, uint32_t lap)
{
    int li = local_find(r, lap);
    if (li >= 0)
        return r->local[li].uap;
    for (size_t i = 0; i < r->confirmed_count; i++)
        if (r->confirmed[i].lap == lap)
            return r->confirmed[i].uap;
    return -1;
}

static void confirm_uap_locked(bredr_registry_t *r, uint32_t lap, uint8_t uap)
{
    size_t i = 0u;
    while (i < r->confirmed_count && r->confirmed[i].lap != lap)
        i++;
    if (i == r->confirmed_count)
    {
        if (r->confirmed_count >= BREDR_REGISTRY_MAX_CONFIRMED)
            return;
        r->confirmed_count++;
    }
    r->confirmed[i].lap = lap;
    r->confirmed[i].uap = uap;
    for (size_t k = 0; k < r->conns_count; k++)
        if (r->conns[k].link->lap == lap)
            r->conns[k].known_uap = known_uap_for(r, lap);
}

void bredr_registry_confirm_uap(bredr_registry_t *r, uint32_t lap, uint8_t uap)
{
    if (!r)
        return;
    LOCK(r);
    confirm_uap_locked(r, lap & BREDR_LAP_MASK, uap);
    UNLOCK(r);
}

void bredr_registry_set_local_adapters(bredr_registry_t *r,
                                       const bredr_local_adapter_t *list, size_t n)
{
    if (!r)
        return;
    LOCK(r);
    r->local_count = 0u;
    for (size_t i = 0; list && i < n && r->local_count < BREDR_REGISTRY_MAX_LOCAL; i++)
    {
        bredr_local_adapter_t *a = &r->local[r->local_count++];
        *a = list[i];
        a->lap &= BREDR_LAP_MASK;
        a->name[DEVICE_NAME_MAX - 1u] = '\0';
    }
    for (size_t i = 0; i < r->conns_count; i++)
    {
        r->conns[i].local_idx = local_find(r, r->conns[i].link->lap);
        r->conns[i].known_uap = known_uap_for(r, r->conns[i].link->lap);
        apply_local_hop_policy(&r->conns[i]);
    }
    UNLOCK(r);
}

/* A local adapter's piconet: its UAP is known, so recovery only has to find
 * CLK1-6 (mismatching candidates are pruned). Re-applied after every reset,
 * which clears uap_valid. */
static void seed_known_uap(bredr_connection_t *c)
{
    bredr_link_t *p = c->link;
    if (c->known_uap < 0 || (p->uap_valid && p->uap == (uint8_t)c->known_uap))
        return;
    /* Recovery (or the hop solver) settled on another UAP: it is wrong. */
    if (p->uap_valid)
        bredr_recovery_reset(p);
    p->uap = (uint8_t)c->known_uap;
    p->uap_valid = 1;
}

/* Remember the sender address of an FHS (inquiry/page response, role
 * switch): the only place a NAP is ever on air. */
static void fhs_learn(bredr_registry_t *r, const bredr_fhs_t *f)
{
    bredr_fhs_addr_t *slot = NULL;
    for (size_t i = 0; i < r->fhs_count; i++)
        if (r->fhs_addrs[i].lap == f->lap && r->fhs_addrs[i].uap == f->uap)
            slot = &r->fhs_addrs[i];
    if (!slot)
    {
        slot = &r->fhs_addrs[r->fhs_next];
        r->fhs_next = (r->fhs_next + 1u) % BREDR_REGISTRY_FHS_ADDRS;
        if (r->fhs_count < BREDR_REGISTRY_FHS_ADDRS)
            r->fhs_count++;
    }
    slot->lap = f->lap;
    slot->uap = f->uap;
    slot->nap = f->nap;
    slot->cod = f->cod;
}

static const bredr_fhs_addr_t *fhs_find(const bredr_registry_t *r, uint32_t lap,
                                        uint8_t uap)
{
    for (size_t i = 0; i < r->fhs_count; i++)
        if (r->fhs_addrs[i].lap == lap && r->fhs_addrs[i].uap == uap)
            return &r->fhs_addrs[i];
    return NULL;
}

/* Try the packet as an FHS on its access code (link UAP; inquiry links use
 * the DCI). The clock is the link's when known, else every CLK1-6. */
static void fhs_scan(bredr_registry_t *r, const bredr_connection_t *c,
                     const bredr_event_t *event)
{
    const bredr_link_t *p = c->link;
    if (!p->uap_valid || event->frame.air_payload_bits < 240u)
        return;
    int clk6 = -1;
    if (p->clk_known)
        clk6 = bredr_link_central_clk_1_6(p, bredr_link_slot(p, event));
    bredr_fhs_t f;
    if (bredr_fhs_extract(&event->frame, p->uap, clk6, &f) == 0)
        fhs_learn(r, &f);
}

static bredr_connection_t *conn_create(bredr_registry_t *r, uint32_t lap)
{
    if (registry_grow((void **)&r->conns, &r->conns_cap, r->conns_count,
             sizeof(*r->conns), BREDR_REGISTRY_CONNS_INIT_CAP) != 0)
        return NULL;
    bredr_link_t *link = (bredr_link_t *)malloc(sizeof(*link));
    if (!link)
        return NULL;
    bredr_link_init(link, lap);
    bredr_connection_t *c = &r->conns[r->conns_count++];
    memset(c, 0, sizeof(*c));
    c->link = link;
    c->connection_id = r->next_id++;
    c->local_idx = local_find(r, link->lap);
    c->known_uap = known_uap_for(r, link->lap);
    apply_local_hop_policy(c);
    c->discovered = disc_find_lap(r, link->lap) != NULL;
    return c;
}

/* Id of the member row (@p lt_addr) of @p conn, created on first use;
 * 0 on allocation failure. */
static uint64_t device_ensure(bredr_registry_t *r, const bredr_connection_t *conn,
                              uint8_t lt_addr)
{
    for (size_t i = 0; i < r->devices_count; i++)
        if (r->devices[i].connection_id == conn->connection_id &&
            r->devices[i].lt_addr == lt_addr)
            return r->devices[i].device_id;

    if (registry_grow((void **)&r->devices, &r->devices_cap, r->devices_count,
             sizeof(*r->devices), BREDR_REGISTRY_DEVICES_INIT_CAP) != 0)
        return 0u;
    bredr_device_entry_t *d = &r->devices[r->devices_count++];
    d->device_id = r->next_id++;
    d->connection_id = conn->connection_id;
    d->lt_addr = lt_addr;
    return d->device_id;
}

/* Active info applies to the link's current (sticky) UAP. */
static int remote_current(const bredr_connection_t *c)
{
    return c->has_remote && c->remote_uap == c->link->uap;
}

int bredr_registry_nap_known(bredr_registry_t *r, uint32_t lap, uint8_t uap)
{
    if (!r)
        return 0;
    lap &= BREDR_LAP_MASK;
    LOCK(r);
    int idx = local_find(r, lap);
    int known = (idx >= 0 && r->local[idx].uap == uap) || fhs_find(r, lap, uap) != NULL ||
                disc_find(r, lap, uap) != NULL;
    const bredr_connection_t *c = known ? NULL : conn_find(r, lap);
    if (c && c->has_remote && c->remote_uap == uap && c->remote.nap_valid)
        known = 1;
    UNLOCK(r);
    return known;
}

int bredr_registry_set_remote_info(bredr_registry_t *r, uint32_t lap, uint8_t uap,
                                   const bredr_remote_info_t *info)
{
    if (!r || !info)
        return -1;
    LOCK(r);
    lap &= BREDR_LAP_MASK;
    /* A page succeeded at this UAP: ground truth, even if the link has
     * since moved to another (it is forced back on its next packet). */
    if (info->have != 0u)
        confirm_uap_locked(r, lap, uap);
    bredr_connection_t *c = conn_find(r, lap);
    if (c && info->have != 0u)
        seed_known_uap(c);
    /* Late results for a UAP the link has since abandoned are dropped. */
    if (c && c->link->uap != uap)
        c = NULL;
    if (c)
    {
        c->remote = *info;
        c->remote.name[DEVICE_NAME_MAX - 1u] = '\0';
        c->remote_uap = uap;
        c->has_remote = 1;
    }
    int stored = c != NULL;
    for (size_t i = 0; i < r->discovered_count; i++)
    {
        bredr_discovered_entry_t *e = &r->discovered[i];
        if (e->d.lap != lap || e->d.uap != uap)
            continue;
        e->remote = *info;
        e->remote.name[DEVICE_NAME_MAX - 1u] = '\0';
        e->has_remote = 1;
        stored = 1;
    }
    UNLOCK(r);
    return stored ? 0 : -1;
}

/* ---------------------------------------------------------------------------
 * Inquiry (discoverable devices)
 * ---------------------------------------------------------------------------*/

static const bredr_discovered_entry_t *disc_find_lap(const bredr_registry_t *r,
                                                     uint32_t lap)
{
    const bredr_discovered_entry_t *best = NULL;
    for (size_t i = 0; i < r->discovered_count; i++)
        if (r->discovered[i].d.lap == lap &&
            (!best || r->discovered[i].last_seen_ms > best->last_seen_ms))
            best = &r->discovered[i];
    return best;
}

static bredr_discovered_entry_t *disc_find(const bredr_registry_t *r, uint32_t lap,
                                           uint8_t uap)
{
    for (size_t i = 0; i < r->discovered_count; i++)
        if (r->discovered[i].d.lap == lap && r->discovered[i].d.uap == uap)
            return &r->discovered[i];
    return NULL;
}

int bredr_registry_note_discovered(bredr_registry_t *r, const bredr_discovered_t *d)
{
    if (!r || !d)
        return -1;
    const uint32_t lap = d->lap & BREDR_LAP_MASK;
    LOCK(r);
    if (!r->discovered)
    {
        r->discovered = (bredr_discovered_entry_t *)calloc(
            BREDR_REGISTRY_MAX_DISCOVERED, sizeof(*r->discovered));
        if (!r->discovered)
        {
            UNLOCK(r);
            return -1;
        }
    }
    const uint64_t now = now_ms();
    bredr_discovered_entry_t *e = NULL;
    for (size_t i = 0; i < r->discovered_count && !e; i++)
        if (r->discovered[i].d.lap == lap && r->discovered[i].d.uap == d->uap &&
            r->discovered[i].d.nap == d->nap)
            e = &r->discovered[i];
    const int is_new = e == NULL;
    if (!e)
    {
        if (r->discovered_count >= BREDR_REGISTRY_MAX_DISCOVERED)
        {
            UNLOCK(r);
            return -1;
        }
        e = &r->discovered[r->discovered_count++];
        memset(e, 0, sizeof(*e));
        e->id = r->next_id++;
        e->first_seen_ms = now;
        e->d.lap = lap;
        e->d.uap = d->uap;
        e->d.nap = d->nap;
    }
    e->last_seen_ms = now;
    e->responses++;
    if (d->cod)
        e->d.cod = d->cod;
    if (d->rssi_valid)
    {
        e->d.rssi = d->rssi;
        e->d.rssi_valid = 1;
    }
    if (d->tx_power_valid)
    {
        e->d.tx_power = d->tx_power;
        e->d.tx_power_valid = 1;
    }
    /* A complete name beats a shortened one; never lose a name. */
    if (d->name[0] && (d->name_complete || !e->d.name_complete))
    {
        snprintf(e->d.name, sizeof(e->d.name), "%s", d->name);
        e->d.name_complete = d->name_complete;
    }

    /* The address is ground truth: enforce its UAP on the LAP's piconet. */
    confirm_uap_locked(r, lap, d->uap);
    bredr_connection_t *c = conn_find(r, lap);
    if (c && !bredr_lap_is_inquiry(lap))
    {
        c->discovered = 1;
        seed_known_uap(c);
        /* The LAP is the central's: give the piconet its Central row. */
        uint64_t id = device_ensure(r, c, BREDR_DEVICE_LT_CENTRAL);
        if (id)
            c->device_id_central = id;
    }
    UNLOCK(r);
    return is_new;
}

static void fill_discovered_snapshot(const bredr_discovered_entry_t *e,
                                     bredr_discovered_snapshot_t *s)
{
    memset(s, 0, sizeof(*s));
    s->id = e->id;
    s->kind = ENTITY_BREDR_DISCOVERED;
    snprintf(s->addr_str, sizeof(s->addr_str), "%02X:%02X:%02X:%02X:%02X:%02X",
             (unsigned)(e->d.nap >> 8), (unsigned)(e->d.nap & 0xFFu), e->d.uap,
             (unsigned)((e->d.lap >> 16) & 0xFFu), (unsigned)((e->d.lap >> 8) & 0xFFu),
             (unsigned)(e->d.lap & 0xFFu));
    snprintf(s->label, sizeof(s->label), "Discoverable");
    s->rssi_db = e->d.rssi;
    s->rssi_valid = e->d.rssi_valid;
    s->first_seen_ms = e->first_seen_ms;
    s->last_seen_ms = e->last_seen_ms;
    s->total_packets = e->responses;
    s->lap = e->d.lap;
    s->uap = e->d.uap;
    s->nap = e->d.nap;
    if (e->d.cod)
    {
        s->cod = e->d.cod;
        s->has_cod = 1;
        bt_cod_format(e->d.cod, s->device_class, sizeof(s->device_class));
    }
    snprintf(s->name, sizeof(s->name), "%s", e->d.name);
    s->tx_power = e->d.tx_power;
    s->tx_power_valid = e->d.tx_power_valid;
    if (e->has_remote)
    {
        const bredr_remote_info_t *ri = &e->remote;
        s->remote = *ri;
        if (ri->have & BREDR_REMOTE_HAVE_NAME)
            snprintf(s->name, sizeof(s->name), "%s", ri->name);
        if (ri->have & BREDR_REMOTE_HAVE_VERSION)
        {
            const char *co = bt_assigned_company_name(ri->manufacturer);
            if (co && strcmp(co, "Unknown") != 0)
                snprintf(s->manufacturer, sizeof(s->manufacturer), "%s", co);
            else
                snprintf(s->manufacturer, sizeof(s->manufacturer), "0x%04X",
                         ri->manufacturer);
        }
    }
}

size_t bredr_registry_get_discovered(const bredr_registry_t *r,
                                     bredr_discovered_snapshot_t *out, size_t max)
{
    if (!r || !out || max == 0u)
        return 0u;
    LOCK(r);
    size_t n = 0u;
    for (size_t i = 0; i < r->discovered_count && n < max; i++)
    {
        const bredr_discovered_entry_t *e = &r->discovered[i];
        if (conn_find(r, e->d.lap))
            continue; /* shown as that piconet's Central */
        fill_discovered_snapshot(e, &out[n++]);
    }
    UNLOCK(r);
    return n;
}

static void fill_connection_snapshot(const bredr_registry_t *r,
                                     const bredr_connection_t *c,
                                     bredr_connection_snapshot_t *s)
{
    const bredr_link_t *p = c->link;
    memset(s, 0, sizeof(*s));
    s->id = c->connection_id;
    s->kind = ENTITY_BREDR_CONNECTION;
    bredr_format_bdaddr(s->addr_str, sizeof(s->addr_str), p->lap, p->uap,
                        p->uap_valid);
    snprintf(s->label, sizeof(s->label), "%s",
             bredr_lap_is_inquiry(p->lap) ? "INQUIRY" : "connection");

    s->combined_rssi_seen =
        rssi_tracker_average(&p->combined_rssi_track, &s->combined_rssi);
    s->central_rssi_seen =
        rssi_tracker_average(&p->central_rssi_track, &s->central_rssi);
    for (unsigned int lt = 0; lt < BREDR_LT_ADDR_COUNT; lt++)
        s->peripheral_rssi_seen[lt] = rssi_tracker_average(
            &p->peripheral_rssi_track[lt], &s->peripheral_rssi[lt]);

    if (s->combined_rssi_seen)
    {
        s->rssi_db = s->combined_rssi;
        s->rssi_valid = 1;
    }
    else if (s->central_rssi_seen)
    {
        s->rssi_db = s->central_rssi;
        s->rssi_valid = 1;
    }

    s->first_seen_ms = clk_to_ms(r, p->first_seen);
    s->last_seen_ms = clk_to_ms(r, p->last_seen);
    s->total_packets = p->total_packets;
    s->packet_rate = packet_rate_get(&p->total_rate, now_sec(r));

    s->lap = p->lap;
    s->uap = p->uap;
    s->uap_valid = p->uap_valid;
    s->clk_known = p->clk_known;
    s->central_clk_1_6 = bredr_link_central_clk_1_6(p, p->last_slot);
    s->tracking_state = p->tracking_state;
    s->discovered = c->discovered;
    _Static_assert(sizeof(s->phy_packets) == sizeof(p->phy_packets),
                   "snapshot PHY counters mirror the link's");
    memcpy(s->phy_packets, p->phy_packets, sizeof(s->phy_packets));
    s->edr_seen = p->edr_seen;
    _Static_assert(sizeof(s->type_counts[0]) == sizeof(p->type_counts[0][0]),
                   "snapshot type counters mirror the link's");
    memset(s->type_counts, 0, sizeof(s->type_counts));
    s->esco_lt_mask = 0u;
    s->unidentified_pkts = p->unidentified_pkts;
    for (unsigned int lt = 0; lt < BREDR_LT_ADDR_COUNT; lt++)
    {
        for (unsigned int dir = 0; dir < 2u; dir++)
            for (unsigned int k = 0; k < BREDR_PKT_KEYS; k++)
                s->type_counts[dir][k] += p->type_counts[lt][dir][k];
        if (bredr_link_esco_state(p, lt, NULL) == BREDR_ESCO_YES)
            s->esco_lt_mask |= (uint8_t)(1u << lt);
    }

    /* Full-clock solving off: nothing is being solved (the link still
     * collects windows, but no solver takes them). */
    if (r->cfg.hop_solver != BREDR_HOP_SOLVER_OFF)
    {
        s->hop_state = p->hop_state;
        s->clk27_valid = bredr_link_clk27(p, &s->clk27_1);
        s->uap_from_hop = p->hop_uap_solved;
        s->afh_used = bredr_link_afh_map(p, r->visible, s->afh_map);
        for (unsigned int ch = 0; ch < BREDR_HOP_CHANNELS; ch++)
            s->afh_unused += s->afh_map[ch] == BREDR_AFH_UNUSED;
    }

    s->central_device_id = c->device_id_central;
    memcpy(s->peripheral_device_id, c->device_id_peripheral,
           sizeof(s->peripheral_device_id));
}

/* Restart recovery on a LAP that has been silent longer than the idle
 * threshold (time going backwards leaves the reference alone). */
static void apply_idle_reset(const bredr_registry_t *r, bredr_connection_t *c,
                             uint32_t clkn)
{
    if (!c->has_last_clkn)
    {
        c->last_clkn = clkn;
        c->has_last_clkn = 1;
        return;
    }
    if (clkn < c->last_clkn)
        return;
    if (r->cfg.idle_reset_clkn && clkn - c->last_clkn > r->cfg.idle_reset_clkn)
        bredr_recovery_reset(c->link);
    c->last_clkn = clkn;
}

/* ---------------------------------------------------------------------------
 * Ingest
 * ---------------------------------------------------------------------------*/

int bredr_registry_submit(bredr_registry_t *r, const bredr_event_t *event,
                          bredr_connection_snapshot_t *touched_out,
                          int *is_newest_out)
{
    if (touched_out)
        memset(touched_out, 0, sizeof(*touched_out));
    if (is_newest_out)
        *is_newest_out = 0;
    if (!r || !event || event->meta.radio_sample_rate_hz == 0u)
        return -1;

    LOCK(r);

    if (!r->has_epoch_base)
    {
        r->clk_base_1600 = bredr_event_rx_clk_1600(event);
        r->epoch_base_ms = now_ms();
        r->has_epoch_base = 1;
    }

    uint32_t lap = event->frame.lap & BREDR_LAP_MASK;
    bredr_connection_t *c = conn_find(r, lap);
    if (!c)
    {
        if (registry_pending_bump(&r->pending, lap) < r->cfg.promote_threshold)
        {
            /* Our own adapter's piconet: a role switch we requested makes
             * the remote send its FHS here, often in a burst too short to
             * promote the LAP. The UAP is known, so read it anyway. */
            int li = local_find(r, lap);
            bredr_fhs_t f;
            if (li >= 0 && event->frame.air_payload_bits >= 240u &&
                bredr_fhs_extract(&event->frame, r->local[li].uap, -1, &f) == 0)
                fhs_learn(r, &f);
            UNLOCK(r);
            return 0;
        }
        registry_pending_forget(&r->pending, lap);
        c = conn_create(r, lap);
        if (!c)
        {
            UNLOCK(r);
            return -1;
        }
    }

    apply_idle_reset(r, c, bredr_event_clkn(event));
    {
        uint32_t rx_clk = bredr_event_rx_clk_1600(event);
        if ((int32_t)(rx_clk - r->latest_rx_clk) > 0)
            r->latest_rx_clk = rx_clk;
    }

    seed_known_uap(c);
    int is_newest = bredr_link_add_packet(c->link, event);
    if (is_newest_out)
        *is_newest_out = is_newest;
    fhs_scan(r, c, event);
    hop_dispatch(r, c);

    /* Materialize member rows at ingest so polling stays a pure read. */
    if (c->link->central_pkts > 0u || (c->discovered && !c->device_id_central))
    {
        uint64_t id = device_ensure(r, c, BREDR_DEVICE_LT_CENTRAL);
        if (id)
            c->device_id_central = id;
    }
    for (unsigned int lt = 0; lt < BREDR_LT_ADDR_COUNT; lt++)
    {
        if (c->link->peripheral_pkts[lt] == 0u)
            continue;
        uint64_t id = device_ensure(r, c, (uint8_t)lt);
        if (id)
            c->device_id_peripheral[lt] = id;
    }

    if (touched_out)
        fill_connection_snapshot(r, c, touched_out);

    UNLOCK(r);
    return 0;
}

/* ---------------------------------------------------------------------------
 * Poll (pure reads)
 * ---------------------------------------------------------------------------*/

size_t bredr_registry_get_connections(const bredr_registry_t *r,
                                      bredr_connection_snapshot_t *out,
                                      size_t max)
{
    if (!r || !out || max == 0u)
        return 0u;
    LOCK(r);
    size_t n = 0u;
    for (size_t i = 0; i < r->conns_count && n < max; i++)
        fill_connection_snapshot(r, &r->conns[i], &out[n++]);
    UNLOCK(r);
    return n;
}

size_t bredr_registry_get_devices(const bredr_registry_t *r,
                                  bredr_device_snapshot_t *out,
                                  size_t max)
{
    if (!r || !out || max == 0u)
        return 0u;
    LOCK(r);
    size_t n = 0u;
    for (size_t i = 0; i < r->devices_count && n < max; i++)
    {
        const bredr_device_entry_t *d = &r->devices[i];
        const bredr_connection_t *owner = conn_by_id(r, d->connection_id);
        if (!owner)
            continue;
        const bredr_link_t *p = owner->link;

        bredr_device_snapshot_t *s = &out[n++];
        memset(s, 0, sizeof(*s));
        s->id = d->device_id;
        s->kind = ENTITY_BREDR_DEVICE;
        s->lt_addr = d->lt_addr;
        s->lap = p->lap;
        s->connection_id = d->connection_id;
        /* Member rows keep showing the last known UAP after tracking loss. */
        bredr_format_bdaddr(s->addr_str, sizeof(s->addr_str), p->lap, p->uap, true);
        if (d->lt_addr == BREDR_DEVICE_LT_CENTRAL)
        {
            snprintf(s->label, sizeof(s->label), "Central");
            const bredr_fhs_addr_t *fa = fhs_find(r, p->lap, p->uap);
            const bredr_discovered_entry_t *de = disc_find_lap(r, p->lap);
            s->discoverable = de != NULL;
            if (de && de->d.uap != p->uap)
                de = NULL; /* identity fields only for the link's UAP */
            /* Active info: the link's own, else what was collected for
             * the device before its piconet was tracked. */
            const bredr_remote_info_t *ri = remote_current(owner) ? &owner->remote
                                            : (de && de->has_remote) ? &de->remote
                                                                     : NULL;
            /* Driver-reported addresses are ground truth; FHS last. */
            if (owner->local_idx >= 0 && r->local[owner->local_idx].uap == p->uap)
            {
                s->nap = r->local[owner->local_idx].nap;
                s->nap_source = BREDR_NAP_LOCAL;
            }
            else if (ri && ri->nap_valid)
            {
                s->nap = ri->nap;
                s->nap_source = BREDR_NAP_HCI;
            }
            else if (de)
            {
                s->nap = de->d.nap;
                s->nap_source = BREDR_NAP_INQUIRY;
            }
            else if (fa)
            {
                s->nap = fa->nap;
                s->nap_source = BREDR_NAP_FHS;
            }
            const uint32_t cod = (fa && fa->cod) ? fa->cod : de ? de->d.cod : 0u;
            if (cod)
            {
                s->cod = cod;
                s->has_cod = 1;
                bt_cod_format(cod, s->device_class, sizeof(s->device_class));
            }
            if (de && de->d.name[0])
                snprintf(s->name, sizeof(s->name), "%s", de->d.name);
            if (owner->local_idx >= 0)
            {
                const bredr_local_adapter_t *a = &r->local[owner->local_idx];
                s->local_adapter = 1;
                if (a->name[0])
                    snprintf(s->name, sizeof(s->name), "%.*s (hci%d)",
                             (int)(DEVICE_NAME_MAX - 16u), a->name, a->dev_id);
                else
                    snprintf(s->name, sizeof(s->name), "hci%d", a->dev_id);
            }
            if (ri)
            {
                s->remote = *ri;
                if (ri->have & BREDR_REMOTE_HAVE_NAME)
                    snprintf(s->name, sizeof(s->name), "%s", ri->name);
                if (ri->have & BREDR_REMOTE_HAVE_VERSION)
                {
                    const char *co = bt_assigned_company_name(ri->manufacturer);
                    if (co && strcmp(co, "Unknown") != 0)
                        snprintf(s->manufacturer, sizeof(s->manufacturer), "%s", co);
                    else
                        snprintf(s->manufacturer, sizeof(s->manufacturer),
                                 "0x%04X", ri->manufacturer);
                }
            }
            for (unsigned int lt = 0; lt < BREDR_LT_ADDR_COUNT; lt++)
                for (unsigned int k = 0; k < BREDR_PKT_KEYS; k++)
                    s->type_counts[BREDR_DIR_FROM_CENTRAL][k] +=
                        p->type_counts[lt][BREDR_DIR_FROM_CENTRAL][k];
            s->rssi_valid = rssi_tracker_average(&p->central_rssi_track, &s->rssi_db);
            s->total_packets = p->central_pkts;
            s->packet_rate = packet_rate_get(&p->central_rate, now_sec(r));
        }
        else
        {
            snprintf(s->label, sizeof(s->label), "LT_ADDR %d", d->lt_addr);
            memcpy(s->type_counts, p->type_counts[d->lt_addr], sizeof(s->type_counts));
            unsigned int tesco = 0u;
            s->esco_state = (int)bredr_link_esco_state(p, d->lt_addr, &tesco);
            s->esco_interval_slots = tesco;
            s->rssi_valid = rssi_tracker_average(
                &p->peripheral_rssi_track[d->lt_addr], &s->rssi_db);
            s->total_packets = p->peripheral_pkts[d->lt_addr];
            s->packet_rate = packet_rate_get(&p->peripheral_rate[d->lt_addr],
                                             now_sec(r));
        }
        s->first_seen_ms = clk_to_ms(r, p->first_seen);
        s->last_seen_ms = clk_to_ms(r, p->last_seen);
        s->uap = p->uap;
        s->uap_valid = p->uap_valid;
    }
    UNLOCK(r);
    return n;
}

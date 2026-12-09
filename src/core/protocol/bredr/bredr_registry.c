/**
 * @file bredr_registry.c
 * @brief BR/EDR registry (see bredr_registry.h).
 */

#include "bredr_registry.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "bredr_clock_recovery.h"
#include "bredr_codec.h"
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
    registry_pending_init(&r->pending, BREDR_REGISTRY_PENDING_CAP);
    pthread_mutex_init(&r->lock, NULL);
}

void bredr_registry_free(bredr_registry_t *r)
{
    if (!r)
        return;
    for (size_t i = 0; i < r->conns_count; i++)
        free(r->conns[i].link);
    free(r->conns);
    free(r->devices);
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

    int is_newest = bredr_link_add_packet(c->link, event);
    if (is_newest_out)
        *is_newest_out = is_newest;

    /* Materialize member rows at ingest so polling stays a pure read. */
    if (c->link->central_pkts > 0u)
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
            s->rssi_valid = rssi_tracker_average(&p->central_rssi_track, &s->rssi_db);
            s->total_packets = p->central_pkts;
            s->packet_rate = packet_rate_get(&p->central_rate, now_sec(r));
        }
        else
        {
            snprintf(s->label, sizeof(s->label), "LT_ADDR %d", d->lt_addr);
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

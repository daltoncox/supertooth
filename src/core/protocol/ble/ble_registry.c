/**
 * @file ble_registry.c
 * @brief BLE registry implementation (see ble_registry.h).
 */

#include "ble_registry.h"
#include "bt_lmp.h"

#include "bt_assigned_numbers.h"
#include "time_util.h"

#include <math.h>
#include <stdlib.h>
#include <stdio.h>
#include <string.h>

/* The lock guards mutable state behind const getters. */
#define LOCK(r) pthread_mutex_lock((pthread_mutex_t *)&(r)->lock)
#define UNLOCK(r) pthread_mutex_unlock((pthread_mutex_t *)&(r)->lock)

/** One advertising PDU, reduced to what the device table records. */
typedef struct {
    uint64_t adv_addr;
    const char *addr_type;
    const char *name;           /**< NULL when not advertised */
    const char *manufacturer;   /**< NULL when not advertised */
    ble_adv_info_t adv_info;
    bool has_adv_info;
    float rssi_db;              /**< NaN when unmeasured */
    bool crc_ok;
    bool is_connect_ind;        /**< the conn_* fields are valid */
    uint32_t conn_access_address;
    uint32_t conn_crc_init;
    uint64_t conn_initiator_addr;
    uint64_t conn_advertiser_addr;
} ble_advertiser_event_t;

/* Shadow-packet delta table (built once, read-only after). */
static pthread_once_t s_shadow_once = PTHREAD_ONCE_INIT;
static void shadow_table_build(void);

/* ---------------------------------------------------------------------------
 * Lifecycle
 * ---------------------------------------------------------------------------*/

void ble_registry_init(ble_registry_t *r, const ble_registry_config_t *cfg)
{
    if (!r)
        return;
    memset(r, 0, sizeof(*r));
    if (cfg)
        r->cfg = *cfg;
    r->next_id = 1u;
    r->pending = calloc((size_t)BLE_PENDING_SETS * BLE_PENDING_WAYS,
                        sizeof(*r->pending));
    pthread_mutex_init(&r->lock, NULL);
    pthread_once(&s_shadow_once, shadow_table_build);
}

void ble_registry_set_enforce_crc(ble_registry_t *r, int on)
{
    if (!r)
        return;
    LOCK(r);
    r->cfg.enforce_crc = on ? 1 : 0;
    UNLOCK(r);
}

void ble_registry_free(ble_registry_t *r)
{
    if (!r)
        return;
    free(r->conns);
    free(r->devices);
    free(r->pending);
    pthread_mutex_destroy(&r->lock);
    memset(r, 0, sizeof(*r));
}

/* ---------------------------------------------------------------------------
 * Connection table (caller holds the lock)
 * ---------------------------------------------------------------------------*/

static ble_connection_t *conn_find(const ble_registry_t *r, uint32_t aa)
{
    for (size_t i = 0; i < r->conns_count; i++)
        if (r->conns[i].link.access_address == aa)
            return &r->conns[i];
    return NULL;
}

/* True when unconfirmed link @p a is a better eviction victim than @p b:
 * no CRCInit candidate beats having one, then fewer packets, then least
 * recently used. */
static bool victim_better(const ble_crc_recovery_t *a, const ble_crc_recovery_t *b)
{
    bool a_cand = a->candidate_count > 0u;
    bool b_cand = b->candidate_count > 0u;
    if (a_cand != b_cand)
        return !a_cand;
    if (a->packets_seen != b->packets_seen)
        return a->packets_seen < b->packets_seen;
    return a->last_used_seq < b->last_used_seq;
}

/* Slot to recycle when the table is full: the best unconfirmed victim, or
 * the least recently used connection when every link is confirmed. */
static size_t conn_victim_index(const ble_registry_t *r)
{
    const ble_crc_recovery_t *best = NULL;
    size_t best_i = 0u;
    for (size_t i = 0; i < r->conns_count; i++)
    {
        const ble_crc_recovery_t *e = &r->conns[i].link;
        if (e->state == BLE_CONNECTION_CONFIRMED)
            continue;
        if (!best || victim_better(e, best))
        {
            best = e;
            best_i = i;
        }
    }
    if (best)
        return best_i;

    for (size_t i = 1; i < r->conns_count; i++)
        if (r->conns[i].link.last_used_seq < r->conns[best_i].link.last_used_seq)
            best_i = i;
    return best_i;
}

static ble_connection_t *conn_create(ble_registry_t *r, uint32_t aa)
{
    ble_connection_t *c;
    if (r->conns_count >= BLE_REGISTRY_CONNS_MAX)
        c = &r->conns[conn_victim_index(r)];
    else if (registry_grow((void **)&r->conns, &r->conns_cap, r->conns_count,
                           sizeof(*r->conns), BLE_REGISTRY_CONNS_INIT_CAP) == 0)
        c = &r->conns[r->conns_count++];
    else
        return NULL;

    uint64_t now = now_ms();
    memset(c, 0, sizeof(*c));
    c->link.access_address = aa;
    c->link.state = BLE_CONNECTION_COLLECTING;
    c->connection_id = r->next_id++;
    c->first_seen_ms = now;
    c->last_seen_ms = now;
    r->stats.promoted++;
    return c;
}

/* True when @p a and @p b can be one AA read with bit errors: at most
 * BLE_AA_ERROR_MAX_BITS bits differ, in any pattern, or every differing bit
 * lies in one BLE_AA_ERROR_BURST_SPAN-bit run. Weak packets flip isolated
 * bits and short runs, often in two or more places (live ghosts had 3-4
 * bits in two clusters). Only ever applied together with a matching
 * CRCInit, so a false merge needs a 24-bit CRCInit collision and an AA in
 * a ~1.2e6 pattern set out of 2^32: ~1.6e-11 per noise frame and link. */
static bool aa_error_copy(uint32_t a, uint32_t b)
{
    const uint32_t x = a ^ b;
    if ((unsigned int)__builtin_popcount(x) <= BLE_AA_ERROR_MAX_BITS)
        return true;
    const unsigned int lo = (unsigned int)__builtin_ctz(x);
    const unsigned int hi = 31u - (unsigned int)__builtin_clz(x);
    return hi - lo < BLE_AA_ERROR_BURST_SPAN;
}

/* Confirmed connection whose AA is an error copy of @p aa (aa_error_copy)
 * and whose CRCInit is @p crc_init: @p aa is then that link's packet with
 * AA bit errors (a valid CRC under the link's CRCInit cannot be a
 * coincidence), not a new connection. NULL when none. */
static ble_connection_t *conn_find_ghost_parent(const ble_registry_t *r,
                                               uint32_t aa, uint32_t crc_init)
{
    for (size_t i = 0; i < r->conns_count; i++)
    {
        const ble_crc_recovery_t *l = &r->conns[i].link;
        if (l->state == BLE_CONNECTION_CONFIRMED && l->crc_init == crc_init &&
            aa_error_copy(l->access_address, aa))
            return &r->conns[i];
    }
    return NULL;
}

/* Another confirmed link with @p c's CRCInit and an AA that is an error
 * copy of @p c's (aa_error_copy):
 * one of the two is the other's AA bit-error copy. NULL when none. */
static ble_connection_t *conn_find_sibling(const ble_registry_t *r,
                                           const ble_connection_t *c)
{
    for (size_t i = 0; i < r->conns_count; i++)
    {
        const ble_crc_recovery_t *l = &r->conns[i].link;
        if (&r->conns[i] != c && l->state == BLE_CONNECTION_CONFIRMED &&
            l->crc_init == c->link.crc_init &&
            aa_error_copy(l->access_address, c->link.access_address))
            return &r->conns[i];
    }
    return NULL;
}

/* Credit @p hits accepted packets to AA @p aa of link @p c: its own AA or
 * an alias. An alias that has carried clearly more packets than the
 * current AA (over twice as many, plus 2, so a burst of copies cannot flip
 * a young link) becomes the AA: the true AA wins whichever confirmed
 * first. */
static void conn_note_aa(ble_connection_t *c, uint32_t aa, unsigned long hits)
{
    if (aa == c->link.access_address)
    {
        c->aa_hits += hits;
        return;
    }
    unsigned int i = 0u;
    while (i < c->alias_count && c->alias_aa[i] != aa)
        i++;
    if (i == c->alias_count)
    {
        if (c->alias_count < BLE_CONN_ALIASES)
            c->alias_count++;
        else
        {
            /* Full: replace the alias with the fewest hits. */
            i = 0u;
            for (unsigned int k = 1u; k < BLE_CONN_ALIASES; k++)
                if (c->alias_hits[k] < c->alias_hits[i])
                    i = k;
        }
        c->alias_aa[i] = aa;
        c->alias_hits[i] = 0u;
    }
    c->alias_hits[i] += hits;
    if (c->alias_hits[i] > 2u * c->aa_hits + 2u)
    {
        const uint32_t old_aa = c->link.access_address;
        const unsigned long old_hits = c->aa_hits;
        c->link.access_address = aa;
        c->aa_hits = c->alias_hits[i];
        c->alias_aa[i] = old_aa;
        c->alias_hits[i] = old_hits;
    }
}

/* Make alias @p aa link @p c's AA (a CONNECT_IND named it). */
static void conn_promote_alias(ble_connection_t *c, uint32_t aa)
{
    for (unsigned int i = 0u; i < c->alias_count; i++)
        if (c->alias_aa[i] == aa)
        {
            c->alias_aa[i] = c->link.access_address;
            const unsigned long h = c->alias_hits[i];
            c->alias_hits[i] = c->aa_hits;
            c->aa_hits = h;
            c->link.access_address = aa;
            return;
        }
}

/* Fold link @p from (an AA bit-error copy) into @p into: its packets,
 * per-PHY counts and AAs move over, then @p from is removed. Removal
 * moves the table's last entry, so pointers die: returns @p into's new
 * address. */
static ble_connection_t *conn_fold(ble_registry_t *r, ble_connection_t *into,
                                   ble_connection_t *from)
{
    const ble_connection_t f = *from;
    const uint32_t into_aa = into->link.access_address;
    const size_t idx = (size_t)(from - r->conns);
    if (idx + 1u < r->conns_count)
        r->conns[idx] = r->conns[r->conns_count - 1u];
    r->conns_count--;
    ble_connection_t *c = conn_find(r, into_aa);
    if (!c)
        return NULL;

    c->link.packets_seen += f.link.packets_seen;
    c->link.packets_accepted += f.link.packets_accepted;
    for (unsigned int k = 0u; k < 4u; k++)
        c->phy_packets[k] += f.phy_packets[k];
    if (f.first_seen_ms && f.first_seen_ms < c->first_seen_ms)
        c->first_seen_ms = f.first_seen_ms;
    if (!c->device_id_central)
        c->device_id_central = f.device_id_central;
    if (!c->device_id_peripheral)
        c->device_id_peripheral = f.device_id_peripheral;
    conn_note_aa(c, f.link.access_address, f.aa_hits);
    for (unsigned int i = 0u; i < f.alias_count; i++)
        conn_note_aa(c, f.alias_aa[i], f.alias_hits[i]);
    return c;
}

/* ---------------------------------------------------------------------------
 * Shadow packets (see BLE_SHADOW_*)
 *
 * A PDU bit error at position p (on-air order, from the PDU start) changes
 * the CRCInit a frame reverses to by a fixed delta: the CRC is linear, so
 * the error acts like a change of the LFSR's initial state, whatever the
 * PDU length or contents. The table holds the delta of every error burst
 * of up to BLE_SHADOW_BURST_SPAN bits, with the burst's last bit position,
 * so a frame can be tested against a confirmed link's CRCInit by lookup.
 * Errors in the received CRC field are tested directly (the syndrome is
 * the flipped CRC bits).
 * ---------------------------------------------------------------------------*/

#define SHADOW_POSITIONS (8u * BLE_PDU_MAX_BYTES)

typedef struct {
    uint32_t delta;
    uint16_t last_bit;
} shadow_delta_t;

static shadow_delta_t *s_shadow;
static size_t s_shadow_count;

static int shadow_cmp(const void *pa, const void *pb)
{
    const shadow_delta_t *a = pa, *b = pb;
    if (a->delta != b->delta)
        return a->delta < b->delta ? -1 : 1;
    return (int)a->last_bit - (int)b->last_bit;
}

static void shadow_table_build(void)
{
    static uint32_t single[SHADOW_POSITIONS];
    static uint8_t e[BLE_PDU_MAX_BYTES];
    for (unsigned int p = 0u; p < SHADOW_POSITIONS; p++)
    {
        e[p / 8u] = (uint8_t)(1u << (p % 8u));
        single[p] = ble_crc_reverse_init(e, p / 8u + 1u, 0u);
        e[p / 8u] = 0u;
    }
    /* Bursts with both end bits set: 1 + 1 + 2 + ... patterns per start. */
    size_t per = 1u;
    for (unsigned int w = 2u; w <= BLE_SHADOW_BURST_SPAN; w++)
        per += 1u << (w - 2u);
    s_shadow = malloc(SHADOW_POSITIONS * per * sizeof(*s_shadow));
    if (!s_shadow)
        return;
    size_t n = 0u;
    for (unsigned int p = 0u; p < SHADOW_POSITIONS; p++)
        for (unsigned int w = 1u; w <= BLE_SHADOW_BURST_SPAN; w++)
        {
            if (p + w > SHADOW_POSITIONS)
                break;
            const unsigned int inner = w > 2u ? w - 2u : 0u;
            for (unsigned int m = 0u; m < (1u << inner); m++)
            {
                uint32_t d = single[p];
                if (w > 1u)
                    d ^= single[p + w - 1u];
                for (unsigned int k = 0u; k < inner; k++)
                    if (m >> k & 1u)
                        d ^= single[p + 1u + k];
                s_shadow[n].delta = d & BLE_CRC_MASK;
                s_shadow[n].last_bit = (uint16_t)(p + w - 1u);
                n++;
            }
        }
    qsort(s_shadow, n, sizeof(*s_shadow), shadow_cmp);
    s_shadow_count = n;
}

/* True when CRCInit offset @p delta is an error burst inside the first
 * @p pdu_bits bits of the PDU. */
static bool shadow_delta_known(uint32_t delta, unsigned int pdu_bits)
{
    size_t lo = 0u, hi = s_shadow_count;
    while (lo < hi)
    {
        const size_t mid = lo + (hi - lo) / 2u;
        if (s_shadow[mid].delta < delta)
            lo = mid + 1u;
        else
            hi = mid;
    }
    /* Equal deltas sort by last bit: the first is the earliest burst. */
    return lo < s_shadow_count && s_shadow[lo].delta == delta &&
           s_shadow[lo].last_bit < pdu_bits;
}

/* True when the frame (dewhitened @p pdu, received CRC @p rx_crc, reversed
 * CRCInit @p cand_init) is @p c's packet with one short error burst. */
static bool frame_is_shadow_of(const ble_connection_t *c, uint32_t cand_init,
                               const uint8_t *pdu, unsigned int pdu_bytes,
                               uint32_t rx_crc)
{
    const uint32_t delta = (cand_init ^ c->link.crc_init) & BLE_CRC_MASK;
    if (!delta)
        return false;   /* same CRCInit: an AA error copy, merged instead */
    if (shadow_delta_known(delta, 8u * pdu_bytes))
        return true;
    const uint32_t syn = (ble_crc_calc(pdu, pdu_bytes, c->link.crc_init) ^
                          rx_crc) & BLE_CRC_MASK;
    const unsigned int lo = (unsigned int)__builtin_ctz(syn);
    const unsigned int hi = 31u - (unsigned int)__builtin_clz(syn);
    return hi - lo < BLE_SHADOW_BURST_SPAN;
}

/* The confirmed link (other than AA @p aa itself) this frame is a shadow
 * packet of, the busiest if several; NULL when none. */
static ble_connection_t *conn_find_shadow_parent(const ble_registry_t *r,
                                                 uint32_t aa, uint32_t cand_init,
                                                 const uint8_t *pdu,
                                                 unsigned int pdu_bytes,
                                                 uint32_t rx_crc)
{
    ble_connection_t *best = NULL;
    for (size_t i = 0; i < r->conns_count; i++)
    {
        ble_connection_t *c = (ble_connection_t *)&r->conns[i];
        const ble_crc_recovery_t *l = &c->link;
        if (l->state != BLE_CONNECTION_CONFIRMED || l->access_address == aa ||
            (unsigned int)__builtin_popcount(l->access_address ^ aa) >
                BLE_SHADOW_AA_BITS)
            continue;
        if (best && l->packets_accepted <= best->link.packets_accepted)
            continue;
        if (frame_is_shadow_of(c, cand_init, pdu, pdu_bytes, rx_crc))
            best = c;
    }
    return best;
}

/* Remove link @p c. Moves the table's last entry: pointers die. */
static void conn_remove(ble_registry_t *r, ble_connection_t *c)
{
    const size_t idx = (size_t)(c - r->conns);
    if (idx + 1u < r->conns_count)
        r->conns[idx] = r->conns[r->conns_count - 1u];
    r->conns_count--;
}

/* Count a frame on AA @p aa rejected as @p c's shadow; returns that AA's
 * total. */
static unsigned long conn_note_shadow(ble_connection_t *c, uint32_t aa)
{
    unsigned int i = 0u;
    while (i < c->shadow_count && c->shadow_aa[i] != aa)
        i++;
    if (i == c->shadow_count)
    {
        if (c->shadow_count < BLE_CONN_ALIASES)
            c->shadow_count++;
        else
        {
            i = 0u;
            for (unsigned int k = 1u; k < BLE_CONN_ALIASES; k++)
                if (c->shadow_hits[k] < c->shadow_hits[i])
                    i = k;
        }
        c->shadow_aa[i] = aa;
        c->shadow_hits[i] = 0u;
    }
    return ++c->shadow_hits[i];
}

/* Shadow gate for a data frame on AA @p aa. Returns true to drop it.
 *
 * - No confirmed link of its own: dropped as the shadow of a confirmed
 *   link P, and an unconfirmed entry it had (which could never confirm now)
 *   goes. If P confirmed first under shadows of a real link (whose frames
 *   now look like P's shadows), that AA soon carries more frames than P
 *   ever accepted: P is removed instead and the frame goes on to the vote.
 * - Its own link is confirmed too (both confirmed before either was seen
 *   as the other's shadow): the link with clearly fewer accepted packets
 *   is the shadow; once P leads, this link is removed. */
static bool shadow_gate(ble_registry_t *r, uint32_t aa, uint32_t cand_init,
                        const uint8_t *pdu, unsigned int pdu_bytes,
                        uint32_t rx_crc)
{
    ble_connection_t *p = conn_find_shadow_parent(r, aa, cand_init, pdu,
                                                  pdu_bytes, rx_crc);
    if (!p)
        return false;
    ble_connection_t *own = conn_find(r, aa);
    if (own && own->link.state == BLE_CONNECTION_CONFIRMED)
    {
        if (p->link.packets_accepted < 2u * own->link.packets_accepted + 8u)
            return false;
        conn_remove(r, own);
        r->stats.shadow_removed++;
        r->stats.shadow_rejected++;
        return true;
    }
    if (conn_note_shadow(p, aa) > 2u * p->link.packets_accepted + 16u)
    {
        conn_remove(r, p);
        r->stats.shadow_removed++;
        return false;
    }
    if (own)
        conn_remove(r, own);
    r->stats.shadow_rejected++;
    return true;
}

/* Remember a vote candidate (deduplicated per source; FIFO when full). */
static void link_add_candidate(ble_crc_recovery_t *link, ble_crc_candidate_t cand)
{
    cand.crc_init &= BLE_CRC_MASK;
    for (unsigned int i = 0; i < link->candidate_count; i++)
        if (link->candidates[i].crc_init == cand.crc_init &&
            (link->candidates[i].src == cand.src ||
             link->candidates[i].content == cand.content))
            return;   /* same packet, or a repeat of one: no new evidence */

    if (link->candidate_count < BLE_REGISTRY_MAX_CANDIDATES)
    {
        link->candidates[link->candidate_count++] = cand;
        return;
    }
    link->candidates[link->candidate_next] = cand;
    link->candidate_next = (link->candidate_next + 1u) % BLE_REGISTRY_MAX_CANDIDATES;
}

/* Pin the CONNECT_IND CRCInit (replaces an earlier seed). */
static void link_set_seed(ble_crc_recovery_t *link, uint32_t crc_init)
{
    link->seed.crc_init = crc_init & BLE_CRC_MASK;
    link->seed.src = BLE_CAND_SRC_SEED;
    link->seed.content = 0u;
    link->has_seed = true;
}

/* True when two candidates agree and come from different packets with
 * different contents (a seed differs from every packet). */
static bool cand_agrees(const ble_crc_candidate_t *a, const ble_crc_candidate_t *b)
{
    if (a->crc_init != b->crc_init || a->src == b->src)
        return false;
    return a->src == BLE_CAND_SRC_SEED || b->src == BLE_CAND_SRC_SEED ||
           a->content != b->content;
}

/* FNV-1a over the PDU and its CRC. */
static uint32_t pdu_content_hash(const uint8_t *pdu, unsigned int n,
                                 uint32_t rx_crc)
{
    uint32_t h = 2166136261u;
    for (unsigned int i = 0; i < n; i++)
        h = (h ^ pdu[i]) * 16777619u;
    for (unsigned int i = 0; i < 3u; i++)
        h = (h ^ ((rx_crc >> (8u * i)) & 0xFFu)) * 16777619u;
    return h;
}

/* ---------------------------------------------------------------------------
 * First-sight table (caller holds the lock)
 * ---------------------------------------------------------------------------*/

static ble_pending_entry_t *pending_set(const ble_registry_t *r, uint32_t aa)
{
    uint32_t h = (aa * 0x9E3779B1u) >> 17u;   /* 15 bits = 32768 sets */
    return &r->pending[(size_t)(h % BLE_PENDING_SETS) * BLE_PENDING_WAYS];
}

static ble_pending_entry_t *pending_find(const ble_registry_t *r, uint32_t aa)
{
    if (!r->pending)
        return NULL;
    ble_pending_entry_t *set = pending_set(r, aa);
    for (unsigned int w = 0; w < BLE_PENDING_WAYS; w++)
        if (set[w].count && set[w].aa == aa)
            return &set[w];
    return NULL;
}

/* Insert @p aa, evicting the set's least recently used entry. */
static ble_pending_entry_t *pending_insert(ble_registry_t *r, uint32_t aa)
{
    ble_pending_entry_t *set = pending_set(r, aa);
    ble_pending_entry_t *victim = &set[0];
    for (unsigned int w = 0; w < BLE_PENDING_WAYS; w++)
    {
        if (!set[w].count)
        {
            victim = &set[w];
            break;
        }
        if (set[w].seq < victim->seq)
            victim = &set[w];
    }
    if (victim->count)
        r->stats.pending_evictions++;
    r->stats.pending_inserts++;
    memset(victim, 0, sizeof(*victim));
    victim->aa = aa;
    return victim;
}

/* Connection for the CONNECT_IND AA @p aa, created at once. Any pending
 * sightings carry over as vote candidates. */
static ble_connection_t *conn_acquire_forced(ble_registry_t *r, uint32_t aa)
{
    ble_connection_t *c = conn_find(r, aa);
    if (c)
        return c;
    ble_pending_entry_t *e = pending_find(r, aa);
    c = conn_create(r, aa);
    if (c && e)
    {
        for (unsigned int i = 0; i < e->cand_count; i++)
            link_add_candidate(&c->link, e->cand[i]);
        c->first_sample = e->first_sample;
    }
    if (e)
        memset(e, 0, sizeof(*e));
    return c;
}

/* Connection for data AA @p aa, or NULL while it is still only pending.
 * The AA is promoted once two of its packets agree on a CRCInit (the
 * packet in hand then confirms it in gate_data_pdu) or after
 * BLE_REGISTRY_PROMOTE_THRESHOLD sightings. */
static ble_connection_t *conn_acquire_data(ble_registry_t *r, uint32_t aa,
                                           ble_crc_candidate_t cand,
                                           uint64_t sample)
{
    ble_connection_t *c = conn_find(r, aa);
    if (c || !r->pending)
        return c;

    ble_pending_entry_t *e = pending_find(r, aa);
    if (!e)
    {
        e = pending_insert(r, aa);
        e->first_sample = sample;
    }
    e->count++;
    e->seq = ++r->pending_seq;

    bool agrees = false;
    for (unsigned int i = 0; i < e->cand_count; i++)
        if (cand_agrees(&e->cand[i], &cand))
            agrees = true;

    if (!agrees && e->count < BLE_REGISTRY_PROMOTE_THRESHOLD)
    {
        for (unsigned int i = 0; i < e->cand_count; i++)
            if (e->cand[i].content == cand.content)
                return NULL;   /* a repeat: keep the diverse ones */
        if (e->cand_count < BLE_PENDING_CANDIDATES)
            e->cand[e->cand_count++] = cand;
        else
        {
            e->cand[e->cand_next] = cand;
            e->cand_next = (e->cand_next + 1u) % BLE_PENDING_CANDIDATES;
        }
        return NULL;
    }

    /* Earlier sightings become the new link's vote candidates; the packet
     * in hand is gated against them next. Its own sighting was counted
     * here, so the link starts at count - 1 packets. */
    unsigned long earlier = e->count - 1u;
    uint64_t first = e->first_sample;
    ble_pending_entry_t saved = *e;
    memset(e, 0, sizeof(*e));
    c = conn_create(r, aa);
    if (!c)
        return NULL;
    for (unsigned int i = 0; i < saved.cand_count; i++)
        link_add_candidate(&c->link, saved.cand[i]);
    c->link.packets_seen = earlier;
    c->first_sample = first;
    return c;
}

static void note_confirm(ble_registry_t *r, ble_connection_t *c,
                         uint64_t sample, uint32_t rate_hz, bool via_seed)
{
    if (via_seed)
        r->stats.confirmed_seed++;
    else
        r->stats.confirmed_vote++;
    if (rate_hz && sample >= c->first_sample && c->first_sample)
    {
        double dt = (double)(sample - c->first_sample) / (double)rate_hz;
        r->stats.confirm_latency_sum_s += dt;
        r->stats.confirm_latency_n++;
        if (dt > r->stats.confirm_latency_max_s)
            r->stats.confirm_latency_max_s = dt;
    }
}

/* CRC gate for one dewhitened data PDU. Caller holds the lock.
 *
 * A confirmed link accepts PDUs whose CRC matches its CRCInit. An
 * unconfirmed link confirms the CRCInit implied by @p cand once another
 * packet (or the CONNECT_IND seed) implied the same value. Returns true
 * and sets *crc_init_out on accept. */
static bool gate_data_pdu(ble_registry_t *r, ble_connection_t *c,
                          const uint8_t *pdu, unsigned int pdu_bytes,
                          uint32_t rx_crc, ble_crc_candidate_t cand,
                          uint64_t sample, uint32_t rate_hz,
                          uint32_t *crc_init_out)
{
    ble_crc_recovery_t *link = &c->link;
    link->packets_seen++;
    link->last_used_seq = ++r->seq;
    rx_crc &= BLE_CRC_MASK;

    if (link->state == BLE_CONNECTION_CONFIRMED)
    {
        if (ble_crc_calc(pdu, pdu_bytes, link->crc_init) != rx_crc)
            return false;
        link->packets_accepted++;
        *crc_init_out = link->crc_init;
        return true;
    }

    bool via_seed = link->has_seed && cand_agrees(&link->seed, &cand);
    /* Stored candidates agreeing with this packet. link_add_candidate()
     * keeps no two with one CRCInit from the same source or contents, so
     * each is independent evidence. */
    unsigned int votes = 0u;
    for (unsigned int i = 0; i < link->candidate_count; i++)
        if (cand_agrees(&link->candidates[i], &cand))
            votes++;
    /* A busy AA (BLE_BUSY_AA_FRAMES frames before this one) needs two
     * earlier agreeing packets; a seed always suffices. */
    const bool busy = link->packets_seen > BLE_BUSY_AA_FRAMES + 1u;
    const unsigned int need = busy ? 2u : 1u;
    if (!via_seed && votes < need)
    {
        if (votes > 0u && !c->busy_defer_sample)
        {
            c->busy_defer_sample = sample ? sample : 1u;
            c->busy_defer_seen = link->packets_seen;
            r->stats.busy_deferred++;
        }
        link_add_candidate(link, cand);
        return false;
    }
    if (c->busy_defer_sample)
    {
        r->stats.confirmed_busy++;
        r->stats.busy_delay_frames += link->packets_seen - c->busy_defer_seen;
        if (rate_hz && sample >= c->busy_defer_sample)
        {
            const double dt = (double)(sample - c->busy_defer_sample) /
                              (double)rate_hz;
            r->stats.busy_delay_sum_s += dt;
            if (dt > r->stats.busy_delay_max_s)
                r->stats.busy_delay_max_s = dt;
        }
        c->busy_defer_sample = 0u;
    }

    link->state = BLE_CONNECTION_CONFIRMED;
    link->crc_init = cand.crc_init;
    link->candidate_count = 0u;
    link->candidate_next = 0u;
    link->has_seed = false;
    link->packets_accepted++;
    note_confirm(r, c, sample, rate_hz, via_seed);
    *crc_init_out = cand.crc_init;
    return true;
}

/* ---------------------------------------------------------------------------
 * Device table (caller holds the lock)
 * ---------------------------------------------------------------------------*/

/* Row for advertiser @p addr, created on first sight; NULL on allocation
 * failure. Creating a row may move the table: earlier row pointers die. */
static ble_device_entry_t *device_ensure(ble_registry_t *r, uint64_t addr)
{
    for (size_t i = 0; i < r->devices_count; i++)
        if (r->devices[i].adv_addr == addr)
            return &r->devices[i];

    if (registry_grow((void **)&r->devices, &r->devices_cap, r->devices_count,
                      sizeof(*r->devices), BLE_REGISTRY_DEVICES_INIT_CAP) != 0)
        return NULL;
    ble_device_entry_t *d = &r->devices[r->devices_count++];
    memset(d, 0, sizeof(*d));
    d->adv_addr = addr;
    d->device_id = r->next_id++;
    d->first_seen_ms = d->last_seen_ms = now_ms();
    return d;
}

static void device_ingest_locked(ble_registry_t *r, const ble_advertiser_event_t *ev)
{
    ble_device_entry_t *d = device_ensure(r, ev->adv_addr);
    if (!d)
        return;

    uint64_t now = now_ms();
    if (d->total_packets == 0u)
        d->first_seen_ms = now;
    d->last_seen_ms = now;
    d->total_packets++;
    packet_rate_add(&d->rate, now / 1000u);

    if (!isnan(ev->rssi_db))
        rssi_tracker_add(&d->rssi, (double)now / 1000.0, ev->rssi_db, 0u);
    if (ev->addr_type && ev->addr_type[0])
        snprintf(d->addr_type, sizeof(d->addr_type), "%s", ev->addr_type);
    if (ev->name)
        snprintf(d->name, sizeof(d->name), "%s", ev->name);
    if (ev->manufacturer)
        snprintf(d->manufacturer, sizeof(d->manufacturer), "%s", ev->manufacturer);
    if (ev->has_adv_info)
        ble_adv_info_merge(&d->adv_info, &ev->adv_info);

    if (!ev->is_connect_ind || !ev->crc_ok)
        return;

    /* CONNECT_IND: link both peers to the connection and seed its CRCInit.
     * The conns table is separate from devices, so c survives the device
     * rows created below; device pointers do not, hence the id. */
    /* A link already confirmed under an AA bit-error copy of this AA (same
     * CRCInit, aa_error_copy) is this connection: the CONNECT_IND's AA
     * is CRC-checked, so it becomes the link's AA. */
    ble_connection_t *c = conn_find_ghost_parent(r, ev->conn_access_address,
                                                 ev->conn_crc_init);
    if (c && c->link.access_address != ev->conn_access_address)
    {
        ble_connection_t *own = conn_find(r, ev->conn_access_address);
        if (own)
            c = conn_fold(r, c, own);
        if (c)
        {
            conn_note_aa(c, ev->conn_access_address, 0u);
            conn_promote_alias(c, ev->conn_access_address);
        }
    }
    else
        c = conn_acquire_forced(r, ev->conn_access_address);
    ble_device_entry_t *init = device_ensure(r, ev->conn_initiator_addr);
    uint64_t init_id = init ? init->device_id : 0u;
    ble_device_entry_t *adv = device_ensure(r, ev->conn_advertiser_addr);
    if (!c || !init || !adv)
        return;

    /* The initiator (InitA) becomes the central, the advertiser (AdvA)
     * the peripheral (Core Spec Vol 6, Part B, 4.5). */
    c->device_id_central = init_id;
    c->device_id_peripheral = adv->device_id;
    c->link.last_used_seq = ++r->seq;
    if (c->link.state != BLE_CONNECTION_CONFIRMED)
        link_set_seed(&c->link, ev->conn_crc_init);
}

/* Fill one connection snapshot. Caller holds the lock. */
static void fill_connection_snapshot(const ble_registry_t *r,
                                     const ble_connection_t *c,
                                     ble_connection_snapshot_t *s)
{
    const ble_crc_recovery_t *e = &c->link;
    memset(s, 0, sizeof(*s));
    s->id = c->connection_id;
    s->kind = ENTITY_BLE_CONNECTION;
    snprintf(s->addr_str, sizeof(s->addr_str), "0x%08X", (unsigned)e->access_address);
    snprintf(s->label, sizeof(s->label), "connection");

    /* Data-frame RSSI, else the mean of the peers' advertising RSSI. */
    s->rssi_valid = rssi_tracker_average(&c->rssi, &s->rssi_db);
    if (!s->rssi_valid)
    {
        double sum = 0.0;
        int n = 0;
        for (size_t k = 0; k < r->devices_count; k++)
        {
            const ble_device_entry_t *a = &r->devices[k];
            float adv_rssi;
            if (((c->device_id_central && a->device_id == c->device_id_central) ||
                 (c->device_id_peripheral && a->device_id == c->device_id_peripheral)) &&
                rssi_tracker_average(&a->rssi, &adv_rssi))
            {
                sum += adv_rssi;
                n++;
            }
        }
        if (n > 0)
        {
            s->rssi_db = (float)(sum / (double)n);
            s->rssi_valid = 1;
        }
    }
    s->first_seen_ms = c->first_seen_ms;
    s->last_seen_ms = c->last_seen_ms;
    s->total_packets = e->packets_seen;
    s->packet_rate = packet_rate_get(&c->rate, now_ms() / 1000u);
    s->access_address = e->access_address;
    s->crc_init_confirmed = (e->state == BLE_CONNECTION_CONFIRMED) ? 1 : 0;
    s->crc_init = e->crc_init;
    s->candidate_count = e->candidate_count + (e->has_seed ? 1u : 0u);
    s->state = (int)e->state;
    s->device_id_central = c->device_id_central;
    s->device_id_peripheral = c->device_id_peripheral;
    memcpy(s->phy_packets, c->phy_packets, sizeof(s->phy_packets));
    s->last_phy = c->phy_packets[0] + c->phy_packets[1] + c->phy_packets[2] +
                          c->phy_packets[3]
                      ? c->last_phy
                      : -1;
}

/* ---------------------------------------------------------------------------
 * Ingest
 * ---------------------------------------------------------------------------*/

/* Reduce an advertising PDU to an advertiser event. @p name and @p manuf
 * are DEVICE_NAME_MAX / DEVICE_MANUF_MAX buffers the event points into.
 * Returns false for PDUs without an advertiser address. */
static bool make_advertiser_event(const ble_packet_t *pkt, float rssi_db,
                                  char *name, char *manuf,
                                  ble_advertiser_event_t *ev)
{
    const ble_adv_pdu_t *adv = &pkt->pdu.adv;
    const ble_address_t *addr = ble_advertiser_addr(adv);
    if (!addr)
        return false;

    memset(ev, 0, sizeof(*ev));
    ev->adv_addr = ble_addr_to_u64(addr->addr);
    ev->addr_type = ble_addr_subtype_name(addr);
    ev->rssi_db = rssi_db;
    ev->crc_ok = pkt->crc_ok != 0u;

    unsigned int adv_len = 0;
    const uint8_t *adv_data = ble_adv_data_bytes(adv, &adv_len);
    ble_adv_parse_name_manuf(adv_data, adv_len, name, DEVICE_NAME_MAX,
                             manuf, DEVICE_MANUF_MAX);
    ev->name = name[0] ? name : NULL;
    ev->manufacturer = manuf[0] ? manuf : NULL;
    if (adv_data && adv_len)
    {
        ble_adv_parse_info(adv_data, adv_len, &ev->adv_info);
        ev->has_adv_info = true;
    }

    ble_connect_ind_params_t params;
    if (adv->pdu_type == BLE_PDU_CONNECT_IND &&
        ble_connect_ind_parse(adv->payload.connect_ind.ll_data, &params) == 0)
    {
        ev->is_connect_ind = true;
        ev->conn_access_address = params.access_address;
        ev->conn_crc_init = params.crc_init;
        ev->conn_initiator_addr = ble_addr_to_u64(adv->payload.connect_ind.init_addr.addr);
        ev->conn_advertiser_addr = ble_addr_to_u64(adv->payload.connect_ind.adv_addr.addr);
    }
    return true;
}

static int submit_advertising(ble_registry_t *r, const ble_event_t *event)
{
    ble_packet_t pkt;
    if (ble_decode_frame(&event->frame, event->meta.channel_index, &pkt) != 0 ||
        !pkt.is_adv_pdu)
        return 0;

    LOCK(r);
    int enforce = r->cfg.enforce_crc;
    UNLOCK(r);
    if (enforce && !pkt.crc_ok)
        return 0;

    char name[DEVICE_NAME_MAX];
    char manuf[DEVICE_MANUF_MAX];
    ble_advertiser_event_t ev;
    if (make_advertiser_event(&pkt, event->meta.rssi_dbr, name, manuf, &ev))
    {
        LOCK(r);
        device_ingest_locked(r, &ev);
        UNLOCK(r);
    }
    return 1;
}

/* True when @p f's preamble + AA demodulated like noise (BLE_JUNK_*). */
static bool frame_looks_junk(const ble_frame_t *f)
{
    return f->quality_valid && f->dev > BLE_JUNK_DEV_MAX &&
           f->dev_cv > BLE_JUNK_DEV_CV_MAX;
}

static int submit_data(ble_registry_t *r, ble_event_t *event,
                       ble_connection_snapshot_t *touched_out)
{
    unsigned int frame_bytes = event->frame.raw_pdu_bytes;
    if (frame_bytes < (BLE_CRC_BYTES + 2u))
        return 0;

    uint8_t pdu[BLE_PDU_MAX_BYTES + BLE_CRC_BYTES];
    if (frame_bytes > (unsigned int)sizeof(pdu))
        frame_bytes = (unsigned int)sizeof(pdu);
    memcpy(pdu, event->frame.raw_pdu, frame_bytes);
    ble_dewhiten(pdu, frame_bytes, event->meta.channel_index);

    unsigned int pdu_bytes = frame_bytes - BLE_CRC_BYTES;
    uint32_t rx_crc = ble_extract_crc(&pdu[pdu_bytes]);
    uint32_t crc_init = 0u;
    bool accepted = false;

    /* Distinct per packet: end sample + channel. */
    const uint64_t sample = event->meta.radio_start_sample_index;
    ble_crc_candidate_t cand = {
        .crc_init = ble_crc_reverse_init(pdu, pdu_bytes, rx_crc),
        .src = (sample << 6u) ^ (uint64_t)event->meta.channel_index,
        .content = pdu_content_hash(pdu, pdu_bytes, rx_crc),
    };

    LOCK(r);
    /* AA bit errors survive the CRC (it covers only the PDU): a frame
     * whose AA has no confirmed link but is an error copy of a confirmed
     * link with the CRCInit this frame implies is that link's packet. A
     * stray entry the copy already had is folded in. */
    const uint32_t rx_aa = event->frame.access_address;
    ble_connection_t *own = conn_find(r, rx_aa);
    if (!own || own->link.state != BLE_CONNECTION_CONFIRMED)
    {
        ble_connection_t *parent = conn_find_ghost_parent(r, rx_aa,
                                                          cand.crc_init);
        if (parent)
        {
            if (own)
                parent = conn_fold(r, parent, own);
            if (parent)
            {
                event->frame.access_address = parent->link.access_address;
                r->stats.ghost_aa_merged++;
            }
        }
    }
    /* Shadow gate: a confirmed link's packet with AA and PDU bit errors
     * (BLE_SHADOW_*) never opens or confirms a link of its own. */
    if (event->frame.access_address == rx_aa &&
        shadow_gate(r, rx_aa, cand.crc_init, pdu, pdu_bytes, rx_crc))
    {
        UNLOCK(r);
        return 0;
    }
    /* Junk gate: a frame with noise-like preamble + AA demodulation and no
     * confirmed or seeded link to check its CRC against never enters the
     * first-sight table (CRC alone decides on known links). */
    if (frame_looks_junk(&event->frame))
    {
        const ble_connection_t *known = conn_find(r, event->frame.access_address);
        if (!known || (known->link.state != BLE_CONNECTION_CONFIRMED &&
                       !known->link.has_seed))
        {
            r->stats.junk_gated++;
            UNLOCK(r);
            return 0;
        }
    }
    ble_connection_t *c = conn_acquire_data(r, event->frame.access_address,
                                            cand, sample);
    if (c)
    {
        if (!c->sample_rate_hz)
            c->sample_rate_hz = event->meta.radio_sample_rate_hz;
        if (!c->first_sample)
            c->first_sample = sample;
        const bool was_confirmed = c->link.state == BLE_CONNECTION_CONFIRMED;
        accepted = gate_data_pdu(r, c, pdu, pdu_bytes, rx_crc, cand, sample,
                                 event->meta.radio_sample_rate_hz, &crc_init);
        if (accepted && !was_confirmed)
        {
            /* Just confirmed: if another confirmed link has this CRCInit
             * and an AA error copy, the two are one connection (one
             * confirmed under a bit-error copy of the AA first). */
            ble_connection_t *sib = conn_find_sibling(r, c);
            if (sib)
            {
                c = conn_fold(r, sib, c);
                r->stats.ghost_aa_merged++;
            }
        }
        if (accepted && c)
        {
            conn_note_aa(c, rx_aa, 1u);
            event->frame.access_address = c->link.access_address;
            int slot = -1;
            switch (event->frame.phy)
            {
            case RECEIVER_PHY_LE_1M:       slot = BLE_CONN_PHY_1M; break;
            case RECEIVER_PHY_LE_2M:       slot = BLE_CONN_PHY_2M; break;
            case RECEIVER_PHY_LE_CODED_S8: slot = BLE_CONN_PHY_S8; break;
            case RECEIVER_PHY_LE_CODED_S2: slot = BLE_CONN_PHY_S2; break;
            default: break;
            }
            if (slot >= 0)
            {
                c->phy_packets[slot]++;
                c->last_phy = (int)event->frame.phy;
            }
        }
        if (c)
        {
            c->last_seen_ms = now_ms();
            packet_rate_add(&c->rate, c->last_seen_ms / 1000u);
            if (!isnan(event->meta.rssi_dbr))
                rssi_tracker_add_frame(&c->rssi, &event->meta);
            if (touched_out)
                fill_connection_snapshot(r, c, touched_out);
        }
    }
    UNLOCK(r);

    if (!accepted)
        return 0;
    event->frame.crc_ok = 1u;
    event->frame.crc_init = crc_init;
    return 1;
}

int ble_registry_submit(ble_registry_t *r, ble_event_t *event,
                        ble_connection_snapshot_t *touched_out)
{
    if (touched_out)
        memset(touched_out, 0, sizeof(*touched_out));
    if (!r || !event)
        return 0;
    if (event->frame.access_address == BLE_ADVERTISING_AA)
        return submit_advertising(r, event);
    return submit_data(r, event, touched_out);
}

/* ---------------------------------------------------------------------------
 * Poll (pure reads)
 * ---------------------------------------------------------------------------*/

size_t ble_registry_get_devices(const ble_registry_t *r,
                                ble_device_snapshot_t *out, size_t max)
{
    if (!r || !out || max == 0u)
        return 0u;
    const uint64_t now_sec = now_ms() / 1000u;
    LOCK(r);
    size_t n = 0u;
    for (size_t i = 0; i < r->devices_count && n < max; i++)
    {
        const ble_device_entry_t *d = &r->devices[i];
        ble_device_snapshot_t *s = &out[n++];
        memset(s, 0, sizeof(*s));
        s->id = d->device_id;
        s->kind = ENTITY_BLE_DEVICE;
        uint8_t addr[BLE_ADDR_LEN];
        for (unsigned int b = 0; b < BLE_ADDR_LEN; b++)
            addr[b] = (uint8_t)(d->adv_addr >> (8u * b));
        ble_format_addr(s->addr_str, addr);
        snprintf(s->label, sizeof(s->label), "Advertiser");
        s->rssi_valid = rssi_tracker_average(&d->rssi, &s->rssi_db);
        s->first_seen_ms = d->first_seen_ms;
        s->last_seen_ms = d->last_seen_ms;
        s->total_packets = d->total_packets;
        s->packet_rate = packet_rate_get(&d->rate, now_sec);
        s->adv_addr = d->adv_addr;
        snprintf(s->addr_type, sizeof(s->addr_type), "%s", d->addr_type);
        snprintf(s->name, sizeof(s->name), "%s", d->name);
        snprintf(s->manufacturer, sizeof(s->manufacturer), "%s", d->manufacturer);
        ble_adv_info_format_services(&d->adv_info, s->services, sizeof(s->services));
        if (d->adv_info.has_appearance)
            bt_assigned_appearance_format(d->adv_info.appearance,
                                          s->appearance, sizeof(s->appearance));
        if (d->adv_info.has_flags)
            ble_adv_flags_format(d->adv_info.flags, s->flags, sizeof(s->flags));
        if (d->adv_info.has_cod)
        {
            s->cod = d->adv_info.cod;
            s->has_cod = 1;
            bt_cod_format(d->adv_info.cod, s->device_class, sizeof(s->device_class));
        }
        if (d->adv_info.has_tx_power)
        {
            s->tx_power = d->adv_info.tx_power;
            s->tx_power_valid = 1;
        }
    }
    UNLOCK(r);
    return n;
}

void ble_registry_get_stats(const ble_registry_t *r, ble_registry_stats_t *out)
{
    if (!out)
        return;
    memset(out, 0, sizeof(*out));
    if (!r)
        return;
    LOCK(r);
    *out = r->stats;
    UNLOCK(r);
}

size_t ble_registry_get_connections(const ble_registry_t *r,
                                    ble_connection_snapshot_t *out, size_t max)
{
    if (!r || !out || max == 0u)
        return 0u;
    LOCK(r);
    size_t n = 0u;
    for (size_t i = 0; i < r->conns_count && n < max; i++)
    {
        const ble_connection_t *c = &r->conns[i];
        if (r->cfg.enforce_crc && c->link.state != BLE_CONNECTION_CONFIRMED)
            continue;
        fill_connection_snapshot(r, c, &out[n++]);
    }
    UNLOCK(r);
    return n;
}

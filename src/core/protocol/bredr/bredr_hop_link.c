/**
 * @file bredr_hop_link.c
 * @brief Per-link hop-sequence state: window collection, applying solved
 *        windows, locked-clock verification and the AFH map (see
 *        bredr_hop.h for the method, bredr_link.h for the API).
 */

#include "bredr_link.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "bredr_codec.h"

/** A window's best clock needs at least this many basic hits to count. */
#define HOP_MIN_HITS 4
/** UAP choice margin: the winner's hits over its chain must be at least
 * 5/4 of the best rival's on the same windows, and HOP_RIVAL_GAP more. */
#define HOP_RIVAL_NUM 5
#define HOP_RIVAL_DEN 4
#define HOP_RIVAL_GAP 6
/** Locked clock: a verification window with at most this many hits is bad;
 * HOP_LOSS_WINDOWS bad windows in a row drop the lock. A wrong clock gets
 * ~0.8 hits per 64 packets; the true one >= 3 even on sparse maps. */
#define HOP_BAD_HITS 1
#define HOP_LOSS_WINDOWS 2
/** Locked clock: re-solve one window in HOP_RECHECK_EVERY; the lock drops
 * when HOP_RECHECK_LOSS re-solves in a row miss it. This catches a twin
 * clock (see bredr_hop_fit_t) that matched until a carry separated it. */
#define HOP_RECHECK_EVERY 8
#define HOP_RECHECK_LOSS 2

static int hop_debug(void)
{
    static int on = -1;
    if (on < 0)
        on = getenv("SUPERTOOTH_HOP_DEBUG") != NULL;
    return on;
}

static void clear_window(bredr_link_t *link)
{
    link->hop_nobs = 0;
    link->hop_gen++; /* a window in flight no longer applies */
}

static void clear_hyps(bredr_link_t *link)
{
    link->hop_nhyp = 0;
    memset(link->hop_hyp, 0, sizeof(link->hop_hyp));
}

void bredr_link_hop_reset(bredr_link_t *link)
{
    if (!link)
        return;
    clear_window(link);
    clear_hyps(link);
    link->hop_state = BREDR_HOP_IDLE;
    link->hop_uap_solved = 0;
    link->hop_ver_n = link->hop_ver_hits = link->hop_ver_bad = 0;
    link->hop_recheck_skip = link->hop_recheck_bad = 0;
    link->hop_last_central_valid = 0;
}

/* Install @p n hypotheses for a window of kind @p tracked. A different set
 * (or kind) restarts collection and every track. */
static void set_hyps(bredr_link_t *link, int tracked, const uint8_t *uap,
                     const uint8_t *off, int n)
{
    int same = link->hop_window_tracked == tracked && link->hop_nhyp == n;
    for (int i = 0; same && i < n; i++)
        same = link->hop_hyp[i].uap == uap[i] && link->hop_hyp[i].off == off[i];
    if (same)
        return;
    clear_window(link);
    clear_hyps(link);
    link->hop_window_tracked = tracked;
    link->hop_nhyp = n;
    for (int i = 0; i < n; i++)
    {
        link->hop_hyp[i].uap = uap[i];
        link->hop_hyp[i].off = off[i];
    }
    if (link->hop_state != BREDR_HOP_LOCKED)
        link->hop_state = BREDR_HOP_SEARCHING;
}

static void add_obs(bredr_link_t *link, uint32_t p, uint8_t ch, uint8_t slots)
{
    if (link->hop_nobs < BREDR_HOP_WINDOW)
    {
        link->hop_obs[link->hop_nobs].p = p;
        link->hop_obs[link->hop_nobs].ch = ch;
        link->hop_obs[link->hop_nobs].slots = slots;
        link->hop_nobs++;
    }
}

/* Slot whose channel the packet in slot @p p (@p slots long) used, tracking
 * the newest central packet (see bredr_hop_ref_slot()). */
static uint32_t reference_slot(bredr_link_t *link, uint32_t p, uint8_t slots)
{
    uint32_t ref = bredr_hop_ref_slot(p, link->hop_last_central_valid,
                                      link->hop_last_central_p,
                                      link->hop_last_central_slots);
    if (!(p & 1u))
    {
        link->hop_last_central_p = p;
        link->hop_last_central_slots = slots;
        link->hop_last_central_valid = 1;
    }
    return ref;
}

/* AFH evidence from one packet heard on @p ch whose basic channel is @p b. */
static void afh_note(bredr_link_t *link, int b, int ch, uint32_t slot)
{
    uint32_t t = slot ? slot : 1u;
    link->afh_used_at[ch] = t;
    if (b != ch)
        link->afh_unused_at[b] = t;
}

/* Locked clock: check the packet against its predicted basic channel. */
static void verify_locked(bredr_link_t *link, uint32_t p, int ch, uint8_t slots,
                          uint32_t slot)
{
    uint32_t ref = reference_slot(link, p, slots);
    int b = bredr_hop_basic(&link->hop_addr, link->hop_base + ref);
    afh_note(link, b, ch, slot);

    link->hop_ver_hits += b == ch;
    if (++link->hop_ver_n < BREDR_HOP_WINDOW)
        return;
    link->hop_ver_bad = link->hop_ver_hits <= HOP_BAD_HITS ? link->hop_ver_bad + 1 : 0;
    if (hop_debug())
        fprintf(stderr, "[hop] %06X slot=%u verify hits=%d/%d bad=%d\n", link->lap,
                slot, link->hop_ver_hits, BREDR_HOP_WINDOW, link->hop_ver_bad);
    link->hop_ver_n = link->hop_ver_hits = 0;
    if (link->hop_ver_bad >= HOP_LOSS_WINDOWS)
        bredr_link_hop_reset(link); /* the clock no longer predicts the hops */
}

/* Surviving acquisition candidates as hypotheses (UAP, offset); returns the
 * count, or 0 if there are more than BREDR_HOP_MAX_HYP. */
static int candidate_hyps(const bredr_link_t *link, uint8_t *uap, uint8_t *off)
{
    int n = 0;
    for (int c = 0; c < BREDR_CLK6_CANDIDATES; c++)
    {
        if (link->recovery_candidates[c] < 0)
            continue;
        if (n == BREDR_HOP_MAX_HYP)
            return 0;
        uap[n] = (uint8_t)link->recovery_candidates[c];
        off[n] = (uint8_t)((c - (int)(link->recovery_first_pkt_time & 0x3Fu)) & 0x3F);
        n++;
    }
    return n;
}

void bredr_link_hop_observe(bredr_link_t *link, const bredr_event_t *event,
                            uint32_t slot, int lock_ok)
{
    if (!link || !event || !event->frame.has_header || link->hop_disabled ||
        bredr_lap_is_inquiry(link->lap) ||
        event->meta.channel_index >= BREDR_HOP_CHANNELS)
        return;
    uint8_t ch = (uint8_t)event->meta.channel_index;

    if (link->uap_valid && link->clk_known)
    {
        /* Tracked clock: only packets that validated on it. */
        if (!lock_ok)
            return;
        uint32_t p = slot + (uint32_t)link->clock_offset_total;
        /* The packet validated on the tracked clock, so its header (and
         * with it the packet length) decodes with that clock's CLK1-6. */
        bredr_decoded_header_t hdr;
        uint8_t slots = bredr_header_decode(&event->frame,
                                            bredr_link_central_clk_1_6(link, slot),
                                            BREDR_HEADER_FEC_STRICT, &hdr) < 0
                            ? 0u
                            : bredr_hop_type_slots(hdr.type);
        uint8_t uap = link->uap, off = 0u;
        set_hyps(link, 1, &uap, &off, 1);
        if (link->hop_state == BREDR_HOP_LOCKED)
            /* clock_offset_total keeps p continuous across drift and
             * re-acquisition, so a lock survives a tracking loss; if the
             * new clock is not the same one, verification drops it. */
            verify_locked(link, p, ch, slots, slot);
        add_obs(link, p, ch, slots); /* search window, or a re-check while locked */
        return;
    }

    /* Unresolved UAP: a clean header that every surviving candidate passed
     * (acquisition prunes any candidate it fails). */
    if (!link->recovery_got_first_packet || link->hop_state == BREDR_HOP_LOCKED)
        return;
    bredr_decoded_header_t probe;
    if (bredr_header_decode(&event->frame, 0u, BREDR_HEADER_FEC_STRICT, &probe) < 0)
        return;
    uint8_t uap[BREDR_HOP_MAX_HYP], off[BREDR_HOP_MAX_HYP];
    int n = candidate_hyps(link, uap, off);
    if (n < 2)
        return;
    set_hyps(link, 0, uap, off, n);
    add_obs(link, slot, ch, 0u); /* length unknown: TYPE is whitened per candidate */
}

int bredr_link_hop_take_job(bredr_link_t *link, bredr_hop_job_t *job)
{
    if (!link || !job || link->hop_job_pending ||
        link->hop_nobs < BREDR_HOP_WINDOW || link->hop_nhyp == 0)
        return 0;
    if (link->hop_state == BREDR_HOP_LOCKED &&
        ++link->hop_recheck_skip < HOP_RECHECK_EVERY)
    {
        link->hop_nobs = 0; /* locked: only every HOP_RECHECK_EVERY-th window */
        return 0;
    }
    link->hop_recheck_skip = 0;
    memset(job, 0, sizeof(*job));
    job->lap = link->lap;
    job->gen = link->hop_gen;
    job->tracked = link->hop_window_tracked;
    job->nhyp = link->hop_nhyp;
    for (int i = 0; i < job->nhyp; i++)
    {
        job->uap[i] = link->hop_hyp[i].uap;
        job->off[i] = link->hop_hyp[i].off;
    }
    job->n = link->hop_nobs;
    memcpy(job->obs, link->hop_obs, sizeof(job->obs[0]) * (size_t)job->n);
    link->hop_nobs = 0;
    link->hop_job_pending = 1;
    return 1;
}

/* Lock the full clock: CLK27-1 = base + p, p in the job's numbering
 * (obs.p + off). Back-fills the AFH map from the window. The caller converts
 * hop_base to the tracked numbering if they differ. */
static void lock_clock(bredr_link_t *link, uint8_t uap, uint32_t base,
                       const bredr_hop_job_t *job, uint8_t off)
{
    link->hop_state = BREDR_HOP_LOCKED;
    link->hop_base = base & BREDR_CLK27_1_MASK;
    bredr_hop_addr(&link->hop_addr, link->lap, uap);
    link->hop_ver_n = link->hop_ver_hits = link->hop_ver_bad = 0;
    link->hop_recheck_skip = link->hop_recheck_bad = 0;
    link->hop_last_central_valid = 0;

    uint32_t last_central = 0u;
    uint8_t last_slots = 0u;
    int have_central = 0;
    for (int i = 0; i < job->n; i++)
    {
        uint32_t p = job->obs[i].p + off;
        uint32_t ref = bredr_hop_ref_slot(p, have_central, last_central, last_slots);
        if (!(p & 1u))
        {
            last_central = p;
            last_slots = job->obs[i].slots;
            have_central = 1;
        }
        int b = bredr_hop_basic(&link->hop_addr, base + ref);
        afh_note(link, b, job->obs[i].ch, link->last_slot);
    }
}

/* Follow @p hy's clocks into a new window: a clock near-best again extends
 * its chain, a new near-best clock starts one, the rest are dropped. */
static void update_tracks(bredr_hop_hyp_t *hy, const bredr_hop_fit_t *f, int rival)
{
    bredr_hop_track_t next[BREDR_HOP_TRACKS];
    int nn = 0;
    if (f->hits >= HOP_MIN_HITS)
        for (int i = 0; i < f->ncand && nn < BREDR_HOP_TRACKS; i++)
        {
            bredr_hop_track_t t = {f->cand[i].base, 1, f->cand[i].hits, rival};
            for (int k = 0; k < hy->ntrack; k++)
                if (hy->track[k].base == t.base)
                {
                    t.chain += hy->track[k].chain;
                    t.hits += hy->track[k].hits;
                    t.rival += hy->track[k].rival;
                    break;
                }
            next[nn++] = t;
        }
    memcpy(hy->track, next, sizeof(next[0]) * (size_t)nn);
    hy->ntrack = nn;
}

/* The one clock of @p hy with a full chain, or NULL if none or several
 * (twins still matching: keep waiting). */
static const bredr_hop_track_t *sole_leader(const bredr_hop_hyp_t *hy)
{
    const bredr_hop_track_t *lead = NULL;
    for (int k = 0; k < hy->ntrack; k++)
        if (hy->track[k].chain >= BREDR_HOP_CHAIN)
        {
            if (lead)
                return NULL;
            lead = &hy->track[k];
        }
    return lead;
}

/* Locked: does the re-solved window still put the locked clock near-best?
 * A window whose near-best list is full is at the noise floor (best not far
 * above what random clocks reach) and says nothing either way; otherwise the
 * locked clock is scored directly, so the list's size cap cannot hide it. */
static void apply_recheck(bredr_link_t *link, const bredr_hop_job_t *job)
{
    const bredr_hop_fit_t *f = &job->fit[0];
    if (f->hits < HOP_MIN_HITS || f->ncand >= BREDR_HOP_TOP)
        return; /* window says nothing */
    int tol = f->hits >= 16 ? f->hits / 8 : 2; /* as in bredr_hop_solve() */
    int locked = bredr_hop_score(&link->hop_addr, job->obs, job->n, link->hop_base);
    int ok = locked >= f->hits - tol;
    link->hop_recheck_bad = ok ? 0 : link->hop_recheck_bad + 1;
    if (hop_debug())
        fprintf(stderr, "[hop] %06X recheck %s (locked %d, best %d, %d near-best)\n",
                link->lap, ok ? "ok" : "MISS", locked, f->hits, f->ncand);
    if (link->hop_recheck_bad >= HOP_RECHECK_LOSS)
        bredr_link_hop_reset(link);
}

void bredr_link_hop_apply(bredr_link_t *link, const bredr_hop_job_t *job)
{
    if (!link || !job)
        return;
    link->hop_job_pending = 0;
    if (link->hop_disabled)
        return;
    if (job->gen != link->hop_gen || job->nhyp != link->hop_nhyp ||
        job->tracked != link->hop_window_tracked)
        return;

    if (link->hop_state == BREDR_HOP_LOCKED)
    {
        if (job->tracked)
            apply_recheck(link, job);
        return;
    }

    for (int h = 0; h < job->nhyp; h++)
    {
        int rival = 0;
        for (int o = 0; o < job->nhyp; o++)
            if (o != h && job->fit[o].hits > rival)
                rival = job->fit[o].hits;
        update_tracks(&link->hop_hyp[h], &job->fit[h], rival);
        if (hop_debug())
        {
            const bredr_hop_hyp_t *hy = &link->hop_hyp[h];
            fprintf(stderr, "[hop] %06X slot=%u %s uap=%02X off=%u best=%d near=%d",
                    job->lap, link->last_slot, job->tracked ? "T" : "C",
                    job->uap[h], job->off[h], job->fit[h].hits, job->fit[h].ncand);
            for (int k = 0; k < hy->ntrack && k < 4; k++)
                fprintf(stderr, " [%07X c%d %ld/%ld]", hy->track[k].base,
                        hy->track[k].chain, hy->track[k].hits, hy->track[k].rival);
            fprintf(stderr, "\n");
        }
    }

    if (job->tracked)
    {
        const bredr_hop_track_t *lead = sole_leader(&link->hop_hyp[0]);
        if (lead && link->uap_valid && link->clk_known &&
            link->hop_hyp[0].uap == link->uap)
            lock_clock(link, link->uap, lead->base, job, 0u);
        return;
    }

    /* Unresolved UAP: choose a candidate only on a clear, sustained win. */
    if (link->clk_known)
        return;
    for (int h = 0; h < job->nhyp; h++)
    {
        const bredr_hop_track_t *lead = sole_leader(&link->hop_hyp[h]);
        if (!lead || lead->hits * HOP_RIVAL_DEN < lead->rival * HOP_RIVAL_NUM ||
            lead->hits < lead->rival + HOP_RIVAL_GAP)
            continue;
        uint8_t uap = link->hop_hyp[h].uap, off = link->hop_hyp[h].off;
        uint32_t base = lead->base;
        bredr_link_set_uap(link, uap, (uint8_t)((link->last_slot + off) & 0x3Fu),
                           link->last_slot);
        link->hop_uap_solved = 1;
        clear_hyps(link);
        clear_window(link);
        link->hop_window_tracked = 1;
        link->hop_nhyp = 1;
        link->hop_hyp[0].uap = uap;
        lock_clock(link, uap, base, job, off);
        /* The candidate counted p = slot + off; tracking counts
         * p = slot + clock_offset_total (equal mod 64). */
        link->hop_base = (base + off - (uint32_t)link->clock_offset_total) &
                         BREDR_CLK27_1_MASK;
        if (hop_debug())
            fprintf(stderr, "[hop] %06X UAP %02X chosen by hop evidence\n", link->lap, uap);
        return;
    }
}

int bredr_link_clk27(const bredr_link_t *link, uint32_t *clk27_1)
{
    if (!link || link->hop_state != BREDR_HOP_LOCKED)
        return 0;
    if (clk27_1)
        *clk27_1 = (link->hop_base + link->last_slot +
                    (uint32_t)link->clock_offset_total) &
                   BREDR_CLK27_1_MASK;
    return 1;
}

int bredr_link_afh_map(const bredr_link_t *link,
                       const uint8_t visible[BREDR_HOP_CHANNELS],
                       uint8_t map[BREDR_HOP_CHANNELS])
{
    int used = 0;
    for (int ch = 0; ch < BREDR_HOP_CHANNELS; ch++)
    {
        uint8_t st = BREDR_AFH_UNKNOWN;
        if (link && (!visible || visible[ch]))
        {
            uint32_t now = link->last_slot;
            uint32_t u = link->afh_used_at[ch], x = link->afh_unused_at[ch];
            int u_ok = u && now - u <= BREDR_AFH_MAX_AGE_SLOTS;
            int x_ok = x && now - x <= BREDR_AFH_MAX_AGE_SLOTS;
            if (u_ok && (!x_ok || (int32_t)(u - x) >= 0))
                st = BREDR_AFH_USED;
            else if (x_ok)
                st = BREDR_AFH_UNUSED;
        }
        if (map)
            map[ch] = st;
        used += st == BREDR_AFH_USED;
    }
    return used;
}

/**
 * @file test_hop.c
 * @brief Hop-sequence clock / AFH recovery (bredr_hop.c, bredr_hop_link.c)
 *        on synthetic adaptive-hopping piconets.
 *
 * A piconet is simulated from the kernel itself: CLK27-1 of piconet slot p
 * is base + p; central packets land on their basic channel when it is in
 * the used set, otherwise on some used channel (the solver only relies on
 * basic hits, so the remap target need not follow the spec's formula);
 * peripherals answer on their central's channel.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "bredr_hop.h"
#include "bredr_link.h"
#include "bredr_test_frames.h"
#include "test_assert.h"
#include "test_util.h"

#define T_LAP 0x2B3C4Du

typedef struct
{
    bredr_hop_addr_t addr;
    uint32_t base;
    uint8_t used[BREDR_HOP_CHANNELS];
    uint8_t list[BREDR_HOP_CHANNELS];
    int n_used;
    uint32_t rng;
    uint32_t p;          /* next piconet slot */
    int central_ch;      /* channel of the last central packet */
    uint32_t central_p;
} piconet_t;

static void piconet_init(piconet_t *pc, uint8_t uap, uint32_t base, int n_used,
                         uint32_t seed)
{
    memset(pc, 0, sizeof(*pc));
    bredr_hop_addr(&pc->addr, T_LAP, uap);
    pc->base = base & ~63u; /* p & 63 is CLK1-6 (see bredr_hop_obs_t) */
    pc->rng = seed;
    while (pc->n_used < n_used)
    {
        int ch = (int)(test_lcg_next(&pc->rng) % BREDR_HOP_CHANNELS);
        if (!pc->used[ch])
        {
            pc->used[ch] = 1;
            pc->list[pc->n_used++] = (uint8_t)ch;
        }
    }
    pc->p = 1000u + (test_lcg_next(&pc->rng) % 64u) * 2u;
}

/* Next packet: a central packet every 2-6 slots, half of them answered by
 * a peripheral in the next slot. */
static bredr_hop_obs_t piconet_next(piconet_t *pc)
{
    bredr_hop_obs_t o;
    o.slots = 1u; /* every simulated packet is single-slot */
    if (pc->central_p && pc->p == pc->central_p + 1u)
    {
        o.p = pc->p;
        o.ch = (uint8_t)pc->central_ch; /* same channel as the central */
        pc->p = pc->central_p + 2u * (1u + test_lcg_next(&pc->rng) % 3u);
        pc->central_p = 0u;
        return o;
    }
    int b = bredr_hop_basic(&pc->addr, pc->base + pc->p);
    int ch = pc->used[b] ? b : pc->list[(unsigned)(b * 7 + (int)(pc->p >> 1)) % (unsigned)pc->n_used];
    o.p = pc->p;
    o.ch = (uint8_t)ch;
    if (test_lcg_next(&pc->rng) & 1u)
    {
        pc->central_p = pc->p;
        pc->central_ch = ch;
        pc->p += 1u;
    }
    else
        pc->p += 2u * (1u + test_lcg_next(&pc->rng) % 3u);
    return o;
}

static uint32_t *scratch;

/* The solver puts the true clock at the top of the near-best list. */
static void test_solver_finds_clock(void)
{
    for (uint32_t seed = 1; seed <= 4u; seed++)
    {
        piconet_t pc;
        uint32_t base = (seed * 0x01234567u) & BREDR_CLK27_1_MASK & ~63u;
        piconet_init(&pc, 0xD3, base, 30 + (int)seed * 10, seed);
        bredr_hop_obs_t obs[BREDR_HOP_WINDOW];
        for (int i = 0; i < BREDR_HOP_WINDOW; i++)
            obs[i] = piconet_next(&pc);
        bredr_hop_fit_t fit;
        TEST_ASSERT(bredr_hop_solve(&pc.addr, obs, BREDR_HOP_WINDOW, scratch, &fit) == 0);
        int found = -1;
        for (int i = 0; i < fit.ncand; i++)
            if (fit.cand[i].base == base)
                found = i;
        CHECK(found >= 0, "seed %u: true clock not among %d near-best", seed, fit.ncand);
        if (found >= 0)
            CHECK(fit.cand[found].hits == fit.hits, "seed %u: true clock %d hits, best %d",
                  seed, fit.cand[found].hits, fit.hits);
        CHECK(bredr_hop_score(&pc.addr, obs, BREDR_HOP_WINDOW, base) == fit.hits,
              "seed %u: score disagrees with solve", seed);
    }
}

/* Feed @p n packets of @p pc to a tracked link (p = slot, offset 0),
 * solving windows inline. */
static void feed_tracked(bredr_link_t *link, piconet_t *pc, int n)
{
    for (int i = 0; i < n; i++)
    {
        bredr_hop_obs_t o = piconet_next(pc);
        bredr_event_t ev;
        memset(&ev, 0, sizeof(ev));
        ev.frame.has_header = 1u;
        ev.meta.channel_index = o.ch;
        link->last_slot = o.p;
        bredr_link_hop_observe(link, &ev, o.p, 1);
        bredr_hop_job_t job;
        if (bredr_link_hop_take_job(link, &job))
        {
            bredr_hop_run_job(&job, scratch);
            bredr_link_hop_apply(link, &job);
        }
    }
}

static void tracked_link_init(bredr_link_t *link, uint8_t uap)
{
    bredr_link_init(link, T_LAP);
    link->uap = uap;
    link->uap_valid = 1;
    link->clk_known = 1;
    link->clock_offset_total = 0;
}

/* A tracked link locks the true full clock and keeps it; the AFH map read
 * off it matches the simulated used set. */
static void test_tracked_lock(void)
{
    bredr_link_t *link = malloc(sizeof(*link));
    TEST_ASSERT(link != NULL);
    if (!link)
        return;
    for (uint32_t seed = 1; seed <= 4u; seed++)
    {
        piconet_t pc;
        uint32_t base = (seed * 0x0ABCDEF1u) & BREDR_CLK27_1_MASK & ~63u;
        piconet_init(&pc, 0x53, base, 45, seed + 10u);
        tracked_link_init(link, 0x53);
        feed_tracked(link, &pc, 64 * 12);
        uint32_t clk = 0;
        int locked = bredr_link_clk27(link, &clk);
        CHECK(locked, "seed %u: no lock after 12 windows", seed);
        if (!locked)
            continue;
        CHECK(clk == ((base + link->last_slot) & BREDR_CLK27_1_MASK),
              "seed %u: CLK27-1 %07X, want %07X", seed, clk,
              (base + link->last_slot) & BREDR_CLK27_1_MASK);

        /* Keeps it through many re-checks. */
        feed_tracked(link, &pc, 64 * 40);
        CHECK(bredr_link_clk27(link, &clk) &&
                  clk == ((base + link->last_slot) & BREDR_CLK27_1_MASK),
              "seed %u: lock lost or moved", seed);

        uint8_t map[BREDR_HOP_CHANNELS];
        int used = bredr_link_afh_map(link, NULL, map);
        int wrong = 0;
        for (int ch = 0; ch < BREDR_HOP_CHANNELS; ch++)
            wrong += (map[ch] == BREDR_AFH_USED && !pc.used[ch]) ||
                     (map[ch] == BREDR_AFH_UNUSED && pc.used[ch]);
        CHECK(wrong == 0, "seed %u: %d AFH channels contradict the used set", seed, wrong);
        CHECK(used >= pc.n_used - 2, "seed %u: %d of %d used channels found", seed,
              used, pc.n_used);

        /* A receiver covering channels 0-39 reports nothing about 40-78. */
        uint8_t visible[BREDR_HOP_CHANNELS] = {0};
        memset(visible, 1, 40);
        int used_vis = bredr_link_afh_map(link, visible, map), expect = 0;
        int leaked = 0;
        for (int ch = 0; ch < BREDR_HOP_CHANNELS; ch++)
        {
            leaked += ch >= 40 && map[ch] != BREDR_AFH_UNKNOWN;
            expect += ch < 40 && map[ch] == BREDR_AFH_USED;
        }
        CHECK(leaked == 0, "seed %u: %d unseen channels not unknown", seed, leaked);
        CHECK(used_vis == expect, "seed %u: used count %d, want %d", seed, used_vis, expect);
    }
    free(link);
}

/* A hop-disabled link (one of our adapters' piconets) collects nothing,
 * queues no work and never locks, given traffic that locks a normal one. */
static void test_hop_disabled(void)
{
    bredr_link_t *link = malloc(sizeof(*link));
    TEST_ASSERT(link != NULL);
    if (!link)
        return;
    piconet_t pc;
    piconet_init(&pc, 0x53, 0x0123400u & BREDR_CLK27_1_MASK & ~63u, 45, 7u);
    tracked_link_init(link, 0x53);
    link->hop_disabled = 1;
    int jobs = 0;
    for (int i = 0; i < 64 * 12; i++)
    {
        bredr_hop_obs_t o = piconet_next(&pc);
        bredr_event_t ev;
        memset(&ev, 0, sizeof(ev));
        ev.frame.has_header = 1u;
        ev.meta.channel_index = o.ch;
        link->last_slot = o.p;
        bredr_link_hop_observe(link, &ev, o.p, 1);
        bredr_hop_job_t job;
        jobs += bredr_link_hop_take_job(link, &job);
    }
    uint32_t clk = 0;
    CHECK_U64("no observations", (uint64_t)link->hop_nobs, 0u);
    CHECK_U64("no jobs", (uint64_t)jobs, 0u);
    CHECK_TRUE("idle", link->hop_state == BREDR_HOP_IDLE);
    CHECK_TRUE("no full clock", !bredr_link_clk27(link, &clk));
    free(link);
}

/* A locked clock that stops predicting the hops is dropped. */
static void test_lock_loss(void)
{
    bredr_link_t *link = malloc(sizeof(*link));
    TEST_ASSERT(link != NULL);
    if (!link)
        return;
    piconet_t pc;
    piconet_init(&pc, 0x15, 0x0123440u, 50, 77u);
    tracked_link_init(link, 0x15);
    feed_tracked(link, &pc, 64 * 12);
    TEST_ASSERT(bredr_link_clk27(link, NULL));
    /* Same slots, another piconet clock. */
    pc.base += 0x0040000u;
    feed_tracked(link, &pc, 64 * 6);
    uint32_t clk = 0;
    int locked = bredr_link_clk27(link, &clk);
    CHECK(!locked || clk == ((pc.base + link->last_slot) & BREDR_CLK27_1_MASK),
          "stale clock still reported after the hops changed");
    free(link);
}

/* An unresolved UAP (two surviving CLK1-6 candidates) is decided by the hop
 * sequence: the true candidate wins, tracking starts on its clock, and the
 * full clock is locked. */
static void test_uap_tie_break(void)
{
    static const uint8_t types[] = {BREDR_PT_NULL, BREDR_PT_POLL, BREDR_PT_DH1};
    bredr_link_t *link = malloc(sizeof(*link));
    TEST_ASSERT(link != NULL);
    if (!link)
        return;
    const uint8_t true_uap = 0xD3, rival_uap = 0xF8;
    for (uint32_t seed = 1; seed <= 3u; seed++)
    {
        piconet_t pc;
        uint32_t base = (seed * 0x05A5A5A5u) & BREDR_CLK27_1_MASK & ~63u;
        piconet_init(&pc, true_uap, base, 40, seed + 40u);
        bredr_link_init(link, T_LAP);
        /* Link slots equal piconet slots (true offset 0); the rival reads
         * the same packets 28 slots earlier. */
        link->recovery_got_first_packet = 1;
        link->recovery_first_pkt_time = 0u;
        link->recovery_candidates[0] = true_uap;
        link->recovery_candidates[64 - 28] = rival_uap;

        int decided_at = -1;
        for (int i = 0; i < 64 * 16 && decided_at < 0; i++)
        {
            bredr_hop_obs_t o = piconet_next(&pc);
            bredr_event_t ev;
            memset(&ev, 0, sizeof(ev));
            ev.frame.has_header = 1u;
            ev.frame.header_raw = test_encode_header(
                1u, types[i % 3], 1u, 0u, (uint8_t)(i & 1),
                true_uap, (uint8_t)(o.p & 0x3Fu));
            ev.meta.channel_index = o.ch;
            link->last_slot = o.p;
            bredr_link_hop_observe(link, &ev, o.p, 0);
            bredr_hop_job_t job;
            if (bredr_link_hop_take_job(link, &job))
            {
                bredr_hop_run_job(&job, scratch);
                bredr_link_hop_apply(link, &job);
            }
            if (link->clk_known)
                decided_at = i;
        }
        CHECK(decided_at >= 0, "seed %u: tie never broken", seed);
        if (decided_at < 0)
            continue;
        CHECK(link->uap == true_uap && link->hop_uap_solved,
              "seed %u: chose UAP %02X", seed, link->uap);
        CHECK(bredr_link_central_clk_1_6(link, link->last_slot) == (link->last_slot & 0x3Fu),
              "seed %u: CLK1-6 %u, want %u", seed,
              bredr_link_central_clk_1_6(link, link->last_slot), link->last_slot & 0x3Fu);
        uint32_t clk = 0;
        CHECK(bredr_link_clk27(link, &clk) &&
                  clk == ((base + link->last_slot) & BREDR_CLK27_1_MASK),
              "seed %u: full clock %07X, want %07X", seed, clk,
              (base + link->last_slot) & BREDR_CLK27_1_MASK);
    }
    free(link);
}

/* Which slot's channel a packet used (same-channel rule, packet lengths). */
static void test_reference_slot(void)
{
    CHECK(bredr_hop_type_slots(0x3u) == 1u && bredr_hop_type_slots(0xBu) == 3u &&
              bredr_hop_type_slots(0xFu) == 5u && bredr_hop_type_slots(0xDu) == 3u,
          "type slot counts");
    CHECK(bredr_hop_ref_slot(100u, 1, 90u, 1u) == 100u, "central uses its own slot");
    CHECK(bredr_hop_ref_slot(101u, 1, 100u, 1u) == 100u, "reply to a 1-slot central");
    CHECK(bredr_hop_ref_slot(103u, 1, 100u, 3u) == 100u, "reply to a 3-slot central");
    CHECK(bredr_hop_ref_slot(105u, 1, 100u, 5u) == 100u, "reply to a 5-slot central");
    /* A 1-slot central 3 slots back: the reply answers an unheard central
     * in slot 102. */
    CHECK(bredr_hop_ref_slot(103u, 1, 100u, 1u) == 102u, "unheard central in between");
    CHECK(bredr_hop_ref_slot(105u, 1, 100u, 3u) == 104u, "reply after a 3-slot gap");
    CHECK(bredr_hop_ref_slot(103u, 0, 0u, 0u) == 102u, "no central heard");
    CHECK(bredr_hop_ref_slot(103u, 1, 100u, 0u) == 100u, "unknown length: within 5");
}

int main(void)
{
    scratch = malloc(sizeof(uint32_t) * BREDR_HOP_SCRATCH);
    TEST_ASSERT(scratch != NULL);
    if (!scratch)
        return test_finish("test_hop");
    test_reference_slot();
    test_solver_finds_clock();
    test_tracked_lock();
    test_hop_disabled();
    test_lock_loss();
    test_uap_tie_break();
    free(scratch);
    return test_finish("test_hop");
}

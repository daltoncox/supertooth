/**
 * @file bredr_hop.c
 * @brief BR/EDR hop selection kernel and CLK27 search (see bredr_hop.h).
 *
 * Kernel: Core Spec Vol 2 Part B 2.6.2 (connection state, basic hopping).
 * With X = CLK6-2, Y1 = CLK1, Y2 = 32*CLK1:
 *   channel = bank[(PERM5(X + A, Y1*0x1F ^ C, D) + E + F + Y2) mod 79]
 * with A = A27-23 ^ CLK25-21, B = A22-19, C = A8,6,4,2,0 ^ CLK20-16,
 * D = A18-10 ^ CLK15-7, E = A13,11,9,7,5,3,1, F = 16*CLK27-7 mod 79, and the
 * register bank holding the even channels then the odd ones.
 */

#include "bredr_hop.h"

#include <pthread.h>
#include <string.h>

#define NCH BREDR_HOP_CHANNELS
#define NH (1u << 21) /* CLK27-7 values */

/* PERM5 for every (Z ^ B, C, D): 512 KB, built once. */
static uint8_t perm_table[32][32][512];
static int8_t bank_index[NCH]; /* channel -> register bank position */
static pthread_once_t tables_once = PTHREAD_ONCE_INIT;

static int perm5(int z, int p_high, int p_low)
{
    static const int i1[] = {0, 2, 1, 3, 0, 1, 0, 3, 1, 0, 2, 1, 0, 1};
    static const int i2[] = {1, 3, 2, 4, 4, 3, 2, 4, 4, 3, 4, 3, 3, 2};
    int p[14], zb[5];
    for (int i = 0; i < 9; i++)
        p[i] = (p_low >> i) & 1;
    for (int i = 0; i < 5; i++)
        p[i + 9] = (p_high >> i) & 1;
    for (int i = 0; i < 5; i++)
        zb[i] = (z >> i) & 1;
    for (int i = 13; i >= 0; i--)
        if (p[i])
        {
            int t = zb[i1[i]];
            zb[i1[i]] = zb[i2[i]];
            zb[i2[i]] = t;
        }
    int o = 0;
    for (int i = 0; i < 5; i++)
        o |= zb[i] << i;
    return o;
}

static inline int bank_of(int idx) { return (idx * 2) % NCH; }

static void build_tables(void)
{
    for (int z = 0; z < 32; z++)
        for (int ph = 0; ph < 32; ph++)
            for (int pl = 0; pl < 512; pl++)
                perm_table[z][ph][pl] = (uint8_t)perm5(z, ph, pl);
    for (int i = 0; i < NCH; i++)
        bank_index[bank_of(i)] = (int8_t)i;
}

void bredr_hop_addr(bredr_hop_addr_t *a, uint32_t lap, uint8_t uap)
{
    pthread_once(&tables_once, build_tables);
    uint32_t addr = ((uint32_t)(uap & 0x0Fu) << 24) | (lap & 0xFFFFFFu);
    a->a1 = (uint8_t)((addr >> 23) & 0x1Fu);
    a->b = (uint8_t)((addr >> 19) & 0x0Fu);
    a->c1 = (uint8_t)(((addr >> 4) & 0x10u) | ((addr >> 3) & 0x08u) |
                      ((addr >> 2) & 0x04u) | ((addr >> 1) & 0x02u) |
                      (addr & 0x01u));
    a->d1 = (uint16_t)((addr >> 10) & 0x1FFu);
    a->e = (uint8_t)(((addr >> 7) & 0x40u) | ((addr >> 6) & 0x20u) |
                     ((addr >> 5) & 0x10u) | ((addr >> 4) & 0x08u) |
                     ((addr >> 3) & 0x04u) | ((addr >> 2) & 0x02u) |
                     ((addr >> 1) & 0x01u));
}

int bredr_hop_basic(const bredr_hop_addr_t *a, uint32_t clk27_1)
{
    uint32_t clock = (clk27_1 & BREDR_CLK27_1_MASK) << 1; /* CLK0 = 0 */
    int x = (int)((clock >> 2) & 0x1Fu);
    int y1 = (int)((clock >> 1) & 1u);
    int av = (a->a1 ^ (int)(clock >> 21)) & 0x1F;
    int c = (a->c1 ^ (int)(clock >> 16)) & 0x1F;
    int d = (a->d1 ^ (int)(clock >> 7)) & 0x1FF;
    uint32_t f = ((clock >> 3) & 0x1FFFFF0u) % NCH;
    int perm = perm_table[((x + av) & 0x1F) ^ a->b][(y1 * 0x1F) ^ c][d];
    return bank_of((int)((perm + a->e + f + (uint32_t)(y1 << 5)) % NCH));
}

/* Slot whose channel a packet was sent on: a central packet (even p) its own;
 * a peripheral packet (odd p) answers on its central's channel under AFH, so
 * the central packet heard just before it (within 5 slots), else the slot
 * before. */
static void reference_slots(const bredr_hop_obs_t *obs, int n, uint32_t *ref)
{
    uint32_t last_central = 0u;
    uint8_t last_slots = 0u;
    int have_central = 0;
    for (int i = 0; i < n; i++)
    {
        uint32_t p = obs[i].p;
        ref[i] = bredr_hop_ref_slot(p, have_central, last_central, last_slots);
        if (!(p & 1u))
        {
            last_central = p;
            last_slots = obs[i].slots;
            have_central = 1;
        }
    }
}

int bredr_hop_score(const bredr_hop_addr_t *a, const bredr_hop_obs_t *obs,
                    int n, uint32_t base)
{
    if (!a || !obs || n <= 0 || n > BREDR_HOP_WINDOW)
        return 0;
    uint32_t ref[BREDR_HOP_WINDOW];
    reference_slots(obs, n, ref);
    int hits = 0;
    for (int j = 0; j < n; j++)
        hits += bredr_hop_basic(a, base + ref[j]) == obs[j].ch;
    return hits;
}

/** Seeds (central packets) scanned per window. */
#define SOLVE_SEEDS 8
/** Early abandon: a candidate with fewer than this many hits on the first
 * EARLY_N packets cannot be the best clock of a real window. */
#define EARLY_N 20
#define EARLY_MIN_HITS 3

/* Hits within this of the best count as near-best (see bredr_hop_fit_t). */
static int near_tolerance(int best) { return best >= 16 ? best / 8 : 2; }

/* Near-best list under construction: up to LIST_CAP distinct clocks. */
#define LIST_CAP 64
typedef struct
{
    int n;
    int best;
    bredr_hop_cand_t c[LIST_CAP];
} near_list_t;

static void near_add(near_list_t *l, uint32_t base, int hits)
{
    if (hits > l->best)
        l->best = hits;
    if (hits < l->best - near_tolerance(l->best))
        return;
    for (int i = 0; i < l->n; i++)
        if (l->c[i].base == base)
            return; /* found again from another seed */
    int slot = l->n;
    if (l->n == LIST_CAP)
    {
        slot = 0;
        for (int i = 1; i < l->n; i++)
            if (l->c[i].hits < l->c[slot].hits)
                slot = i;
        if (l->c[slot].hits >= hits)
            return;
    }
    else
        l->n++;
    l->c[slot].base = base;
    l->c[slot].hits = hits;
}

int bredr_hop_solve(const bredr_hop_addr_t *a, const bredr_hop_obs_t *obs,
                    int n, uint32_t *scratch, bredr_hop_fit_t *out)
{
    if (!a || !obs || !scratch || !out || n <= 0 || n > BREDR_HOP_WINDOW)
        return -1;
    pthread_once(&tables_once, build_tables);

    memset(out, 0, sizeof(*out));
    out->hits = -1;

    uint32_t ref[BREDR_HOP_WINDOW];
    reference_slots(obs, n, ref);
    near_list_t list;
    list.n = 0;
    list.best = -1;

    int seeds = 0;
    for (int s = 0; s < n && seeds < SOLVE_SEEDS; s++)
    {
        if (obs[s].p & 1u)
            continue; /* seeds: central slots (CLK1 = 0) */
        seeds++;

        /* Scan G = CLK27-7 of the seed slot in kernel-input order, so the
         * permutation row changes only every 512 values and F = 16*G mod 79
         * advances incrementally. Keep every G whose basic channel is the
         * one heard. */
        uint32_t low6 = obs[s].p & 63u;
        int x = (int)(low6 >> 1);
        int target = bank_index[obs[s].ch];
        uint32_t nc = 0u;
        int f = 0;
        for (uint32_t hi = 0; hi < 4u; hi++)
            for (uint32_t a5 = 0; a5 < 32u; a5++)
            {
                int z = ((x + ((a->a1 ^ (int)a5) & 0x1F)) & 0x1F) ^ a->b;
                for (uint32_t c5 = 0; c5 < 32u; c5++)
                {
                    const uint8_t *row = perm_table[z][(a->c1 ^ (int)c5) & 0x1F];
                    uint32_t gbase = (hi << 19) | (a5 << 14) | (c5 << 9);
                    for (uint32_t d9 = 0; d9 < 512u; d9++)
                    {
                        int idx = row[a->d1 ^ d9] + a->e + f;
                        idx -= idx >= NCH ? NCH : 0;
                        idx -= idx >= NCH ? NCH : 0;
                        idx -= idx >= NCH ? NCH : 0;
                        if (idx == target && nc < BREDR_HOP_SCRATCH)
                            scratch[nc++] = gbase | d9;
                        f += 16;
                        f -= f >= NCH ? NCH : 0;
                    }
                }
            }

        for (uint32_t i = 0; i < nc; i++)
        {
            uint32_t k_seed = (scratch[i] << 6) | low6;
            uint32_t base = (k_seed - obs[s].p) & BREDR_CLK27_1_MASK;
            int hits = 0;
            int j = 0;
            for (; j < n; j++)
            {
                hits += bredr_hop_basic(a, base + ref[j]) == obs[j].ch;
                if (j == EARLY_N - 1 && n > EARLY_N && hits < EARLY_MIN_HITS)
                    break;
            }
            if (j == n)
                near_add(&list, base, hits);
        }
    }

    /* Best first, within tolerance of the final best. */
    out->hits = list.best;
    for (int k = 0; k < BREDR_HOP_TOP; k++)
    {
        int pick = -1;
        for (int i = 0; i < list.n; i++)
            if (list.c[i].hits >= list.best - near_tolerance(list.best) &&
                (pick < 0 || list.c[i].hits > list.c[pick].hits ||
                 (list.c[i].hits == list.c[pick].hits &&
                  list.c[i].base < list.c[pick].base)))
                pick = i;
        if (pick < 0)
            break;
        out->cand[out->ncand++] = list.c[pick];
        list.c[pick].hits = -1000; /* taken */
    }
    return 0;
}

void bredr_hop_run_job(bredr_hop_job_t *job, uint32_t *scratch)
{
    if (!job)
        return;
    for (int h = 0; h < job->nhyp; h++)
    {
        bredr_hop_addr_t a;
        bredr_hop_addr(&a, job->lap, job->uap[h]);
        bredr_hop_obs_t shifted[BREDR_HOP_WINDOW];
        for (int i = 0; i < job->n; i++)
        {
            shifted[i].p = job->obs[i].p + job->off[h];
            shifted[i].ch = job->obs[i].ch;
            shifted[i].slots = job->obs[i].slots;
        }
        if (bredr_hop_solve(&a, shifted, job->n, scratch, &job->fit[h]) < 0)
            job->fit[h].hits = -1;
    }
}

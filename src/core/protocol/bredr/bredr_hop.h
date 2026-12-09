/**
 * @file bredr_hop.h
 * @brief BR/EDR hop-sequence analysis: full piconet clock (CLK27-1) and AFH
 *        channel map recovery from the channels packets are heard on.
 *
 * The header HEC only pins CLK1-6. The hop selection kernel (Core Spec Vol 2
 * Part B 2.6) maps the central address and the full clock to an RF channel,
 * so with CLK1-6 known the remaining CLK27-7 (2^21 values) can be searched
 * against the observed channels.
 *
 * Every piconet seen in practice uses adaptive hopping (AFH): a hop whose
 * basic channel is outside the used set is remapped, and a peripheral answers
 * on its central's channel. The search therefore scores "basic hits" (a
 * packet heard on the basic channel of its slot), which the true clock
 * produces whenever the basic channel is in the map, whatever the map is.
 * The AFH map is then read off the solved clock: a basic hit marks the
 * channel used; a miss marks the basic channel unused and the heard channel
 * used.
 *
 * Per link (see bredr_link_t's hop fields):
 *   - tracked link (UAP and CLK1-6 known): windows of BREDR_HOP_WINDOW
 *     validated packets are solved; BREDR_HOP_CHAIN consecutive windows
 *     agreeing on one clock lock it. Once locked, packets are checked
 *     against the predicted basic channel (O(1) per packet) to maintain the
 *     AFH map and detect loss.
 *   - unresolved UAP (acquisition stuck at 2..BREDR_HOP_MAX_HYP CLK1-6
 *     candidates, e.g. a sniff-mode link whose header alias never breaks):
 *     every candidate is solved on the same windows. A candidate wins when it
 *     chains BREDR_HOP_CHAIN windows AND its hits clearly beat every rival's
 *     on those windows. The margin matters: a wrong candidate's best clock
 *     can be the true clock shifted by the header alias offset, which
 *     reproduces a share of the true hops (the address-bit difference cancels
 *     the CLK6-2 shift in the kernel for some values of CLK25-21) and so
 *     chains too, but always with fewer hits.
 *
 * Solving one window is ~40 ms of CPU per candidate (8 seeds x a 2^21 scan
 * through a 512 KB permutation table), so the registry runs it off the
 * ingest path (bredr_registry.c).
 */

#ifndef BREDR_HOP_H
#define BREDR_HOP_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define BREDR_HOP_CHANNELS 79
#define BREDR_CLK27_1_MASK 0x7FFFFFFu

/** Packets per solve window. */
#define BREDR_HOP_WINDOW 64
/** Consecutive agreeing windows needed to accept a clock. */
#define BREDR_HOP_CHAIN 3
/** Most CLK1-6 candidates solved for an unresolved UAP. */
#define BREDR_HOP_MAX_HYP 4

/** AFH channel states (bredr_connection_snapshot_t::afh_map). */
#define BREDR_AFH_UNKNOWN 0u
#define BREDR_AFH_USED 1u
#define BREDR_AFH_UNUSED 2u

/** Hop states (bredr_link_t::hop_state). */
typedef enum
{
    BREDR_HOP_IDLE = 0,  /**< nothing to solve */
    BREDR_HOP_SEARCHING, /**< collecting / solving windows */
    BREDR_HOP_LOCKED,    /**< full clock known and verified */
} bredr_hop_state_t;

/** Address-derived kernel inputs (A27-0 = UAP[3:0] | LAP). */
typedef struct
{
    uint8_t a1, b, c1, e;
    uint16_t d1;
} bredr_hop_addr_t;

/** One packet: piconet slot count and the RF channel it was heard on. The
 *  numbering must make CLK1-6 = p & 63 (the HEC-validated CLK1-6), so a
 *  solved base always has its low 6 bits clear. */
typedef struct
{
    uint32_t p;
    uint8_t ch;
    /** Slots the packet occupies (1, 3 or 5; 0 = unknown). */
    uint8_t slots;
} bredr_hop_obs_t;

/** Slots occupied by a packet of header TYPE @p type: DM3/DH3/EV4/EV5 (and
 *  their EDR codes) take 3, DM5/DH5 take 5, everything else 1. */
static inline uint8_t bredr_hop_type_slots(uint8_t type)
{
    switch (type & 0x0Fu)
    {
    case 0xAu: case 0xBu: case 0xCu: case 0xDu: return 3u;
    case 0xEu: case 0xFu: return 5u;
    default: return 1u;
    }
}

/** Slot whose hop channel a packet in slot @p p used. A central packet
 *  (even p) uses its own slot. A peripheral reply uses its central's
 *  channel (same-channel rule) when that central packet ended right
 *  before it (@p central_slots long; 0 = unknown length, accept up to a
 *  5-slot gap); otherwise the unheard central was in slot p - 1. */
static inline uint32_t bredr_hop_ref_slot(uint32_t p, int have_central,
                                          uint32_t central_p, uint8_t central_slots)
{
    if (!(p & 1u))
        return p;
    uint32_t gap = p - central_p;
    if (have_central && (central_slots ? gap == central_slots : gap <= 5u))
        return central_p;
    return p - 1u;
}

void bredr_hop_addr(bredr_hop_addr_t *a, uint32_t lap, uint8_t uap);

/** Basic-hopping channel (0..78) of the slot with CLK27-1 = @p clk27_1. */
int bredr_hop_basic(const bredr_hop_addr_t *a, uint32_t clk27_1);

/** Near-best clocks kept per window. */
#define BREDR_HOP_TOP 16

typedef struct
{
    uint32_t base; /**< CLK27-1 of piconet slot p = (base + p) & mask */
    int hits;      /**< basic hits on the window */
} bredr_hop_cand_t;

/**
 * Fit of one hypothesis to a window: every clock within a small tolerance
 * of the best, best first. More than one is common and not noise: clocks
 * whose CLK27-7 differ by a multiple of 79 share F, and over a short window
 * their PERM5 control words often give the same permutation (120
 * permutations, 2^14 control words), so they predict identical channels
 * until a carry separates them. Callers keep all of them and wait.
 */
typedef struct
{
    int hits; /**< best hits (-1: no candidate) */
    int ncand;
    bredr_hop_cand_t cand[BREDR_HOP_TOP];
} bredr_hop_fit_t;

/**
 * Search CLK27-7 for one window.
 *
 * @param scratch      Candidate buffer, at least BREDR_HOP_SCRATCH entries.
 * @return 0, or -1 on bad arguments.
 */
#define BREDR_HOP_SCRATCH (1u << 17)
int bredr_hop_solve(const bredr_hop_addr_t *a, const bredr_hop_obs_t *obs,
                    int n, uint32_t *scratch, bredr_hop_fit_t *out);

/** Basic hits of clock @p base on @p obs. */
int bredr_hop_score(const bredr_hop_addr_t *a, const bredr_hop_obs_t *obs,
                    int n, uint32_t base);

/* ---- solve jobs (link side: bredr_link.h) ------------------------------- */

/** A window ready to solve (a copy: solved without the registry lock). */
typedef struct
{
    uint32_t lap;
    uint32_t gen; /**< bredr_link_t::hop_gen at capture */
    int tracked;  /**< 1: single tracked hypothesis; 0: UAP candidates */
    int nhyp;
    uint8_t uap[BREDR_HOP_MAX_HYP];
    uint8_t off[BREDR_HOP_MAX_HYP]; /**< p = obs.p + off */
    int n;
    bredr_hop_obs_t obs[BREDR_HOP_WINDOW];
    bredr_hop_fit_t fit[BREDR_HOP_MAX_HYP]; /**< filled by bredr_hop_run_job */
} bredr_hop_job_t;

/** Solve every hypothesis of @p job into job->fit. */
void bredr_hop_run_job(bredr_hop_job_t *job, uint32_t *scratch);

#ifdef __cplusplus
}
#endif

#endif /* BREDR_HOP_H */

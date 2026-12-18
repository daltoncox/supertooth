/**
 * @file bredr_clock_recovery.c
 * @brief BR/EDR UAP / CLK1-6 recovery and clock tracking.
 *
 * Acquisition tries all 64 CLK1-6 candidates on each header packet. For every
 * surviving candidate the header is dewhitened, the HEC gives a candidate UAP,
 * and the payload (where checkable) gives a verdict:
 *   PRUNE   - the candidate is impossible;
 *   KEEP    - no evidence either way;
 *   CONFIRM - the payload CRC matched: UAP and clock are solved.
 * A single surviving candidate also solves the link. The CLK1-6 is then
 * narrowed against recent history and handed to bredr_link_set_uap().
 *
 * FHS and the CRC-bearing ACL payloads (DM1/DH1/DM3/DH3/DM5/DH5) are
 * CRC-verified. A payload that cannot be verified (DV, AUX1, SCO/eSCO,
 * truncated, or simply a CRC miss, e.g. encryption) is neutral: it keeps the
 * candidate. A failed header check prunes, as does an FHS reading whose
 * fixed-size payload fails FEC or CRC (the type comes from the candidate's
 * dewhitened header, so this is evidence against that candidate only).
 * DM payloads are not used to prune: on capture replays that made
 * permanent clock aliases (e.g. a link active only every 24 slots) win
 * often enough to produce wrong UAPs.
 *
 * Signal evidence: the channel processor reads the payload's modulation and
 * presence off the signal (frame->phy / payload_presence), independently of
 * the header. A candidate whose dewhitened TYPE contradicts it (an EDR
 * payload under a GFSK-only TYPE, a payload under NULL/POLL, none under
 * anything else, a 2M payload under a 3M TYPE...; bredr_type_fits_signal())
 * gets a strike. It is pruned once its strikes reach BREDR_SIGNAL_STRIKES
 * plus BREDR_SIGNAL_STRIKE_RATIO times the fewest any surviving candidate
 * has: a single verdict can be wrong (collisions), and on a tie that lasts
 * thousands of packets rare wrong verdicts pile up on every candidate, so
 * only a clear lead in contradictions, not a fixed count, may decide it
 * (one wrong prune leaves an alias as the lone, wrongly solved survivor).
 * Evidence that contradicts every surviving candidate is ignored as the
 * likelier error, so it never empties the set. The CLK1-6 choice for a solved UAP and drift tracking use the
 * same check (see narrow_clock_via_history, recover_clock_drift).
 *
 * Once locked, tracking verifies each header against the tracked offset and
 * its +-1/+-2 neighbours (see recover_clock_drift).
 *
 * The recovery clock is the link slot (bredr_link_slot(): receiver slots
 * rounded at the piconet's slot phase). All state lives in bredr_link_t.
 */

#include "bredr_clock_recovery.h"

#include <limits.h>
#include <stdint.h>
#include <string.h>

#include "bredr_codec.h"
#include "bt_bits.h"

/** Contradicting packets that prune a candidate: BREDR_SIGNAL_STRIKES more
 *  than BREDR_SIGNAL_STRIKE_RATIO times the least-contradicted survivor's
 *  count (see the file comment). */
#define BREDR_SIGNAL_STRIKES      3u
#define BREDR_SIGNAL_STRIKE_RATIO 3u

/* Prune threshold given the fewest strikes among the survivors. */
static unsigned int signal_prune_at(unsigned int min_strikes)
{
    return BREDR_SIGNAL_STRIKES + BREDR_SIGNAL_STRIKE_RATIO * min_strikes;
}

typedef enum
{
    VERDICT_PRUNE,
    VERDICT_KEEP,
    VERDICT_CONFIRM,
} recovery_verdict_t;

void bredr_recovery_reset(bredr_link_t *link)
{
    if (!link)
        return;
    for (int i = 0; i < BREDR_CLK6_CANDIDATES; i++)
    {
        link->recovery_candidates[i] = -1;
        link->recovery_strikes[i] = 0u;
    }
    /* link->uap keeps the last known value for device-row display. */
    link->uap_valid = 0;
    link->clock_offset = 0;
    link->drift_candidate = 0;
    link->recovery_first_pkt_time = 0u;
    link->recovery_got_first_packet = 0;
    bredr_link_hop_reset(link);
}

/* Slot-role sanity: the central transmits in even slots (CLK1 0), the
 * peripheral in odd slots. Broadcast (LT_ADDR 0), POLL and FHS never come
 * from a peripheral, and SCO headers (HV1/HV2/HV3) reserve FLOW/ARQN/SEQN
 * as 0. That last rule prunes many wrong candidates on ACL links, but codes
 * 0x6/0x7 are also eSCO packets (2-EV3, EV3/3-EV3), whose headers carry
 * ARQ bits: when the payload's signal is DPSK (@p signal_phy EDR) they can
 * only be 2-EV3/3-EV3, so the rule does not apply. A basic-rate EV3 link
 * still loses its true clock to it (known limitation: HV3 and EV3 share
 * 0x7 and only the payload's eSCO CRC tells them apart). */
static bool header_plausible(const bredr_decoded_header_t *hdr, uint8_t clk6,
                             receiver_phy_t signal_phy)
{
    if ((clk6 & 1u) &&
        (hdr->lt_addr == 0u || hdr->type == BREDR_PT_POLL ||
         hdr->type == BREDR_PT_FHS))
        return false;
    if (bredr_type_info(hdr->type)->family == BREDR_PAYLOAD_FAMILY_SCO &&
        (hdr->flow || hdr->arqn || hdr->seqn) &&
        !(bredr_phy_is_edr(signal_phy) && hdr->type != BREDR_PT_HV1))
        return false;
    return true;
}

/* --- signal evidence ----------------------------------------------------- */

/* Does the frame carry signal evidence that can contradict a TYPE? */
static bool frame_has_signal_evidence(const bredr_frame_t *frame)
{
    return bredr_phy_is_edr(frame->phy) ||
           frame->payload_presence != EDR_PAYLOAD_UNKNOWN;
}

/* The frame's header TYPE under @p clk6 agrees with its signal evidence
 * (true when the header does not decode: no evidence either way). */
static bool frame_fits_signal(const bredr_frame_t *frame, uint8_t clk6)
{
    bredr_decoded_header_t hdr;
    if (bredr_header_decode(frame, clk6, BREDR_HEADER_FEC_TOLERANT, &hdr) < 0)
        return true;
    return bredr_type_fits_signal(hdr.type, frame->phy, frame->payload_presence);
}

/* --- payload checks ------------------------------------------------------ */

/* FHS: 160 bits (18 data bytes + CRC) behind 2/3 FEC. */
#define FHS_BYTES 20u

static recovery_verdict_t verify_fhs(const bredr_frame_t *frame, uint8_t clk6,
                                     uint8_t uap)
{
    const unsigned int air_bits = FHS_BYTES * 12u;
    if (frame->air_payload_bits < air_bits)
        return VERDICT_KEEP;

    uint8_t corrected[FHS_BYTES + 1u];
    unsigned int corrected_bits = 0u;
    if (bredr_fec_decode_2_3(frame->air_payload, air_bits, corrected,
                             &corrected_bits) < 0)
        return VERDICT_PRUNE; /* not an FHS under this candidate's header */

    /* The packet's own CLK1-6 first, then clocks 32-63 (kept from the
     * reference implementation: inquiry/page FHS responses are whitened
     * with a clock that need not match the candidate). */
    uint8_t payload[FHS_BYTES];
    for (int c = -1; c < 64; c = (c < 0) ? 32 : c + 1)
    {
        uint8_t key = (c < 0) ? clk6 : (uint8_t)c;
        bredr_whiten(corrected, corrected_bits, key,
                     BREDR_PAYLOAD_WHITENING_OFFSET, payload, sizeof(payload));
        if (bredr_payload_crc_matches(payload, FHS_BYTES - BREDR_CRC_BYTES, uap))
            return VERDICT_CONFIRM;
    }
    return VERDICT_PRUNE;
}

/* CRC-bearing ACL payloads (DM* behind 2/3 FEC, DH* unprotected): decode as
 * the display path does and confirm on a CRC match. Anything short of a
 * match (truncation, FEC failure, bad length, encrypted CRC) is neutral. */
static recovery_verdict_t verify_acl(const bredr_frame_t *frame, uint8_t clk6,
                                     uint8_t uap)
{
    bredr_packet_t pkt;
    if (bredr_decode_frame(frame, uap, clk6, &pkt) < 0)
        return VERDICT_KEEP;
    return (pkt.payload.acl.has_crc && pkt.payload.acl.crc_ok) ? VERDICT_CONFIRM
                                                               : VERDICT_KEEP;
}

static recovery_verdict_t verify_payload(const bredr_frame_t *frame,
                                         uint8_t clk6, uint8_t type,
                                         uint8_t uap)
{
    /* Header-only frames (synthetic vectors) carry no evidence. */
    if (frame->air_payload_bits == 0u)
        return VERDICT_KEEP;

    switch (type)
    {
    case BREDR_PT_FHS:
        return verify_fhs(frame, clk6, uap);
    default:
        if (bredr_type_info(type)->family == BREDR_PAYLOAD_FAMILY_ACL &&
            bredr_type_info(type)->has_crc)
            return verify_acl(frame, clk6, uap);
        return VERDICT_KEEP;
    }
}

/* --- acquisition --------------------------------------------------------- */

/* Run one header packet against the surviving CLK1-6 candidates. On a solve
 * records link->uap/uap_valid and the CLK1-6 hint in clock_offset and
 * returns 1; returns 0 while still ambiguous. */
static int solve_uap_clock_candidates(bredr_link_t *link,
                                      const bredr_frame_t *frame,
                                      uint32_t clk1)
{
    /* Recovery is only driven by an error-free header. The FEC error count
     * does not depend on CLK1-6, so a header with errors says nothing about
     * any candidate: skip it rather than prune them all. */
    bredr_decoded_header_t probe;
    if (bredr_header_decode(frame, 0u, BREDR_HEADER_FEC_STRICT, &probe) < 0)
        return 0;

    if (!link->recovery_got_first_packet)
    {
        link->recovery_first_pkt_time = clk1;
        memset(link->recovery_strikes, 0, sizeof(link->recovery_strikes));
    }

    /* Pass 1: header/payload verdict and TYPE fit of every candidate. */
    recovery_verdict_t verdict[BREDR_CLK6_CANDIDATES];
    uint8_t cand_uap[BREDR_CLK6_CANDIDATES];
    bool fits[BREDR_CLK6_CANDIDATES];
    const bool evidence = frame_has_signal_evidence(frame);
    int kept_fitting = 0;
    for (int count = 0; count < BREDR_CLK6_CANDIDATES; count++)
    {
        verdict[count] = VERDICT_PRUNE;
        fits[count] = true;
        if (link->recovery_got_first_packet && link->recovery_candidates[count] < 0)
            continue;

        uint8_t clk6 = (uint8_t)((count + (int)(clk1 - link->recovery_first_pkt_time)) & 0x3F);
        bredr_decoded_header_t hdr;
        (void)bredr_header_decode(frame, clk6, BREDR_HEADER_FEC_STRICT, &hdr);
        uint8_t uap = bredr_header_uap(&hdr);
        cand_uap[count] = uap;

        recovery_verdict_t v = VERDICT_PRUNE;
        if (!link->recovery_got_first_packet ||
            uap == (uint8_t)link->recovery_candidates[count])
            v = verify_payload(frame, clk6, hdr.type, uap);
        if ((link->uap_valid && uap != link->uap) ||
            !header_plausible(&hdr, clk6, frame->phy))
            v = VERDICT_PRUNE;
        verdict[count] = v;

        if (v == VERDICT_CONFIRM)
        {
            /* Solved by the payload CRC. */
            link->clock_offset =
                (count - (int)(link->recovery_first_pkt_time & 0x3Fu)) & 0x3F;
            link->uap = uap;
            link->uap_valid = 1;
            return 1;
        }
        if (evidence)
            fits[count] = bredr_type_fits_signal(hdr.type, frame->phy,
                                                 frame->payload_presence);
        if (v == VERDICT_KEEP && fits[count])
            kept_fitting++;
    }

    /* Pass 2: apply. Signal evidence that fits no surviving candidate is
     * the likelier error and is ignored. */
    const bool use_signal = evidence && kept_fitting > 0;
    unsigned int min_strikes = UINT8_MAX;
    for (int count = 0; count < BREDR_CLK6_CANDIDATES; count++)
    {
        if (verdict[count] != VERDICT_KEEP)
            continue;
        if (use_signal && !fits[count] && link->recovery_strikes[count] < UINT8_MAX)
            link->recovery_strikes[count]++;
        if (link->recovery_strikes[count] < min_strikes)
            min_strikes = link->recovery_strikes[count];
    }
    const unsigned int prune_at = signal_prune_at(min_strikes);
    int remaining = 0;
    int last_kept = 0;
    for (int count = 0; count < BREDR_CLK6_CANDIDATES; count++)
    {
        recovery_verdict_t v = verdict[count];
        if (v == VERDICT_KEEP && link->recovery_strikes[count] >= prune_at)
            v = VERDICT_PRUNE;
        if (v == VERDICT_KEEP)
        {
            link->recovery_candidates[count] = cand_uap[count];
            last_kept = count;
            remaining++;
        }
        else
            link->recovery_candidates[count] = -1;
    }
    link->recovery_got_first_packet = 1;

    if (remaining == 1)
    {
        link->clock_offset =
            (last_kept - (int)(link->recovery_first_pkt_time & 0x3Fu)) & 0x3F;
        link->uap = (uint8_t)link->recovery_candidates[last_kept];
        link->uap_valid = 1;
        return 1;
    }
    if (remaining == 0)
        bredr_recovery_reset(link);
    return 0;
}

/** Maximum age of history packets used to narrow CLK1-6 (~5 s of slots). */
#define CLK6_HISTORY_CUTOFF_SLOTS 8000u

/* Drop CLK1-6 candidates (at the current packet) under which clearly more
 * of the link's recent packets, the current one included, decode to a TYPE
 * their signal contradicts than under the best one (signal_prune_at()).
 * Returns the surviving count. */
static int narrow_clock_via_signal(const bredr_link_t *link,
                                   const bredr_event_t *cur_event,
                                   int candidates[64], int n)
{
    if (n <= 1)
        return n;
    unsigned int misfits[64] = {0};
    const uint32_t cur_clk = bredr_link_slot(link, cur_event);
    bool any = false;

    /* The current packet, then history newest first (the queue holds the
     * current packet as its newest entry when it was inserted). */
    for (unsigned int i = 0; i <= link->queue_fill; i++)
    {
        const bredr_event_t *ev = cur_event;
        uint32_t age = 0u;
        if (i > 0u)
        {
            if (link->queue_fill < 2u || i >= link->queue_fill)
                break;
            unsigned int idx = (link->queue_head + BREDR_LINK_QUEUE_SIZE - 1u - i) %
                               BREDR_LINK_QUEUE_SIZE;
            ev = &link->queue[idx];
            age = cur_clk - bredr_link_slot(link, ev);
            if (age > CLK6_HISTORY_CUTOFF_SLOTS)
                break;
        }
        if (!ev->frame.has_header || !frame_has_signal_evidence(&ev->frame))
            continue;
        for (int k = 0; k < n; k++)
        {
            uint8_t clk6_then = (uint8_t)((candidates[k] - (int)(age & 0x3Fu) + 64) & 0x3F);
            if (!frame_fits_signal(&ev->frame, clk6_then))
            {
                misfits[k]++;
                any = true;
            }
        }
    }
    if (!any)
        return n;

    /* The least-contradicted candidate always survives, so this never
     * empties the set. */
    unsigned int min_misfits = UINT_MAX;
    for (int k = 0; k < n; k++)
        if (misfits[k] < min_misfits)
            min_misfits = misfits[k];
    const unsigned int prune_at = signal_prune_at(min_misfits);
    int kept = 0;
    for (int k = 0; k < n; k++)
        if (misfits[k] < prune_at)
            candidates[kept++] = candidates[k];
    return kept;
}

/* Keep only the CLK1-6 candidates under which the link's recent header
 * packets also pass their HEC (CLK1-6 advances one tick per slot). Returns
 * the surviving count. A history header with too many FEC errors carries no
 * clock evidence (the error count does not depend on CLK1-6) and is skipped;
 * one that decodes but matches no candidate still empties the set, which is
 * the guard against locking a wrong UAP. */
static int narrow_clock_via_history(const bredr_link_t *link,
                                    const bredr_event_t *cur_event,
                                    uint8_t uap, int candidates[64], int n)
{
    if (n <= 1 || link->queue_fill < 2)
        return n;

    uint32_t cur_clk = bredr_link_slot(link, cur_event);

    /* The queue is in start-sample order with the current packet newest:
     * walk backwards until packets fall outside the window. */
    for (unsigned int i = 1; i < link->queue_fill && n > 1; i++)
    {
        unsigned int idx = (link->queue_head + BREDR_LINK_QUEUE_SIZE - 1u - i) %
                           BREDR_LINK_QUEUE_SIZE;
        const bredr_event_t *hist = &link->queue[idx];
        uint32_t age = cur_clk - bredr_link_slot(link, hist);
        if (age > CLK6_HISTORY_CUTOFF_SLOTS)
            break;
        bredr_decoded_header_t probe;
        if (bredr_header_decode(&hist->frame, 0u, BREDR_HEADER_FEC_TOLERANT,
                                &probe) < 0)
            continue;

        int kept = 0;
        for (int k = 0; k < n; k++)
        {
            uint8_t clk6_then = (uint8_t)((candidates[k] - (int)(age & 0x3Fu) + 64) & 0x3F);
            if (bredr_header_hec_ok(&hist->frame, uap, clk6_then,
                                    BREDR_HEADER_FEC_TOLERANT))
                candidates[kept++] = candidates[k];
        }
        n = kept;
    }
    return n;
}

/* Circular distance between two CLK1-6 values. */
static int clk6_distance(int a, int b)
{
    int d = a > b ? a - b : b - a;
    return d > 32 ? 64 - d : d;
}

/* Feed a packet to the candidate solver; once the UAP is found, pick the
 * CLK1-6 (narrowed against history, else nearest the solver's hint) and lock
 * the link. Returns 1 if the clock became known. */
static int acquire_uap_and_clock(bredr_link_t *link, const bredr_event_t *event,
                                 uint32_t slot)
{
    const bredr_frame_t *frame = &event->frame;
    if (!solve_uap_clock_candidates(link, frame, slot))
        return 0;

    uint8_t uap = link->uap;
    int hint = link->clock_offset;

    int valid[64];
    int n = 0;
    for (int c = 0; c < 64; c++)
        if (bredr_header_hec_ok(frame, uap, (uint8_t)c, BREDR_HEADER_FEC_TOLERANT))
            valid[n++] = c;

    n = narrow_clock_via_history(link, event, uap, valid, n);
    if (n == 0)
        return 0; /* the UAP may be wrong: keep accumulating */
    n = narrow_clock_via_signal(link, event, valid, n);

    int best = valid[0];
    for (int i = 1; i < n; i++)
        if (clk6_distance(valid[i], hint) < clk6_distance(best, hint))
            best = valid[i];
    bredr_link_set_uap(link, uap, (uint8_t)best, slot);
    return 1;
}

/* --- tracking ------------------------------------------------------------ */

/* Verify the tracked clock_offset against an error-free header. A base hit
 * builds confidence and clears any drift suspicion. A +-1/+-2 hit is parked in
 * drift_candidate and applied only when the next packet misses the base
 * offset with the SAME delta; a conflicting delta clears the suspicion. A
 * packet matching nothing decays tracking_state (losing the clock at 0).
 * Returns 1 only if the packet validated on the tracked clock: a base hit, or
 * the hit that confirms a drift (clock_offset now matches it). A parked or
 * conflicting +-1/+-2 hit returns 0: the tracked clock does not decode it,
 * so it must not be attributed to a role or LT_ADDR. */
static int recover_clock_drift(bredr_link_t *link, const bredr_frame_t *frame,
                               uint32_t slot)
{
    static const int offsets[] = {0, 1, -1, 2, -2};
    uint8_t base = (uint8_t)((slot + link->clock_offset) & 0x3Fu);

    /* A +-1/+-2 hit must also agree with the packet's signal evidence;
     * the base offset is never rejected on it (one wrong verdict must not
     * decay tracking). */
    const bool evidence = frame_has_signal_evidence(frame);
    int k = 0;
    for (; k < 5; k++)
    {
        uint8_t clk6 = (uint8_t)((base + offsets[k] + 64) % 64);
        if (bredr_header_hec_ok(frame, link->uap, clk6, BREDR_HEADER_FEC_STRICT) &&
            (k == 0 || !evidence || frame_fits_signal(frame, clk6)))
            break;
    }

    if (k == 5)
    {
        link->drift_candidate = 0;
        if (link->tracking_state > 0)
            link->tracking_state--;
        if (link->tracking_state == 0)
            link->clk_known = 0;
        return 0;
    }

    int delta = offsets[k];
    if (delta != 0 && link->drift_candidate == 0)
    {
        link->drift_candidate = delta; /* first sighting: hold steady */
        return 0;
    }
    if (delta != 0 && link->drift_candidate != delta)
    {
        link->drift_candidate = 0; /* conflicting evidence */
        return 0;
    }

    /* Base hit, or the same drift confirmed by a second packet. */
    link->clock_offset = (link->clock_offset + delta + 64) % 64;
    link->clock_offset_total += delta;
    link->drift_candidate = 0;
    if (link->tracking_state < 5)
        link->tracking_state++;
    link->clk_known = 1;
    return 1;
}

int bredr_recovery_process(bredr_link_t *link, const bredr_event_t *event)
{
    if (!link || !event || !event->frame.has_header)
        return 0;

    /* One slot mapping for acquisition and tracking alike (it used to be
     * clkn >> 1 here and rx_clk_1600 there, which round differently and
     * disagreed for packets between 0.5 and 0.75 of a slot). */
    uint32_t slot = bredr_link_slot(link, event);
    if (link->uap_valid && link->clk_known)
        return recover_clock_drift(link, &event->frame, slot);
    return acquire_uap_and_clock(link, event, slot);
}

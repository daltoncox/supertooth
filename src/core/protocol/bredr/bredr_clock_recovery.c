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
 * Only FHS and DH1/DH3/DH5 payloads are CRC-verified. Known gaps (inherited,
 * kept as-is so recovery behaviour does not change): FEC-coded ACL payloads
 * (DM1/DM3/DM5/DV) and eSCO/SCO payloads are never verified; a DM1 packet
 * prunes every candidate (its payload-header decode always failed, and DM1
 * is one of the types whose failures prune).
 *
 * Once locked, tracking verifies each header against the tracked offset and
 * its +-1/+-2 neighbours (see recover_clock_drift).
 *
 * The recovery clock is CLK1 (clkn >> 1). All state lives in bredr_link_t.
 */

#include "bredr_clock_recovery.h"

#include <string.h>

#include "bredr_codec.h"
#include "bt_bits.h"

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
        link->recovery_candidates[i] = -1;
    /* link->uap keeps the last known value for device-row display. */
    link->uap_valid = 0;
    link->clock_offset = 0;
    link->drift_candidate = 0;
    link->recovery_first_pkt_time = 0u;
    link->recovery_got_first_packet = 0;
}

/* Slot-role sanity: the central transmits in even slots (CLK1 0), the
 * peripheral in odd slots. Broadcast (LT_ADDR 0), POLL and FHS never come
 * from a peripheral, and SCO headers reserve FLOW/ARQN/SEQN as 0. */
static bool header_plausible(const bredr_decoded_header_t *hdr, uint8_t clk6)
{
    if ((clk6 & 1u) &&
        (hdr->lt_addr == 0u || hdr->type == BREDR_PT_POLL ||
         hdr->type == BREDR_PT_FHS))
        return false;
    if (bredr_type_info(hdr->type)->family == BREDR_PAYLOAD_FAMILY_SCO &&
        (hdr->flow || hdr->arqn || hdr->seqn))
        return false;
    return true;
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
        return VERDICT_PRUNE;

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

/* DH1/DH3/DH5: unprotected ACL payload; the payload header gives the length,
 * then the CRC is checked. */
static recovery_verdict_t verify_dh(const bredr_frame_t *frame,
                                    const bredr_type_info_t *info,
                                    uint8_t clk6, uint8_t uap)
{
    unsigned int size = frame->air_payload_bits;
    unsigned int hdr_bytes = info->acl_header_bytes;
    if (size < hdr_bytes * 8u)
        return VERDICT_KEEP;

    uint8_t payload[BREDR_MAX_AIR_PAYLOAD_BYTES];
    bredr_whiten(frame->air_payload, hdr_bytes * 8u, clk6,
                 BREDR_PAYLOAD_WHITENING_OFFSET, payload, sizeof(payload));
    unsigned int length = bt_bits_read(payload, 3u, hdr_bytes == 2u ? 10u : 5u);
    if (length > info->acl_max_user_bytes)
        return VERDICT_KEEP;

    unsigned int data_bytes = hdr_bytes + length;
    unsigned int total_bits = (data_bytes + BREDR_CRC_BYTES) * 8u;
    if (total_bits > size)
        return VERDICT_KEEP;

    bredr_whiten(frame->air_payload, total_bits, clk6,
                 BREDR_PAYLOAD_WHITENING_OFFSET, payload, sizeof(payload));
    return bredr_payload_crc_matches(payload, data_bytes, uap) ? VERDICT_CONFIRM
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
    case BREDR_PT_DH1:
    case BREDR_PT_DH3:
    case BREDR_PT_DH5:
        return verify_dh(frame, bredr_type_info(type), clk6, uap);
    case BREDR_PT_DM1:
        return VERDICT_PRUNE; /* see "Known gaps" above */
    default:
        return VERDICT_KEEP;
    }
}

/* --- acquisition --------------------------------------------------------- */

/* Run one header packet against the surviving CLK1-6 candidates. On a solve
 * records link->uap/uap_valid and the CLK1-6 hint in clock_offset and
 * returns 1; returns 0 while still ambiguous. */
static int solve_uap_clock_candidates(bredr_link_t *link,
                                      const bredr_frame_t *frame,
                                      uint32_t clkn)
{
    uint32_t clk1 = clkn >> 1;
    if (!link->recovery_got_first_packet)
        link->recovery_first_pkt_time = clk1;

    int remaining = 0;
    int last_kept = 0;
    for (int count = 0; count < BREDR_CLK6_CANDIDATES; count++)
    {
        if (link->recovery_got_first_packet && link->recovery_candidates[count] < 0)
            continue;

        uint8_t clk6 = (uint8_t)((count + (int)(clk1 - link->recovery_first_pkt_time)) & 0x3F);
        recovery_verdict_t verdict = VERDICT_PRUNE;
        uint8_t uap = 0u;

        /* Recovery is only driven by an error-free header. */
        bredr_decoded_header_t hdr;
        if (bredr_header_decode(frame, clk6, BREDR_HEADER_FEC_STRICT, &hdr) >= 0)
        {
            uap = bredr_header_uap(&hdr);
            if (!link->recovery_got_first_packet ||
                uap == (uint8_t)link->recovery_candidates[count])
                verdict = verify_payload(frame, clk6, hdr.type, uap);
            if ((link->uap_valid && uap != link->uap) ||
                !header_plausible(&hdr, clk6))
                verdict = VERDICT_PRUNE;
        }

        switch (verdict)
        {
        case VERDICT_PRUNE:
            link->recovery_candidates[count] = -1;
            break;
        case VERDICT_KEEP:
            link->recovery_candidates[count] = uap;
            last_kept = count;
            remaining++;
            break;
        case VERDICT_CONFIRM:
            link->clock_offset =
                (count - (int)(link->recovery_first_pkt_time & 0x3Fu)) & 0x3F;
            link->uap = uap;
            link->uap_valid = 1;
            return 1;
        }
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

/* Keep only the CLK1-6 candidates under which the link's recent header
 * packets also pass their HEC (CLK1-6 advances one tick per slot). Returns
 * the surviving count. A history packet whose header fails FEC prunes every
 * candidate (inherited behaviour). */
static int narrow_clock_via_history(const bredr_link_t *link,
                                    const bredr_event_t *cur_event,
                                    uint8_t uap, int candidates[64], int n)
{
    if (n <= 1 || link->queue_fill < 2)
        return n;

    uint32_t cur_clk = bredr_event_rx_clk_1600(cur_event);

    /* The queue is in start-sample order with the current packet newest:
     * walk backwards until packets fall outside the window. */
    for (unsigned int i = 1; i < link->queue_fill && n > 1; i++)
    {
        unsigned int idx = (link->queue_head + BREDR_LINK_QUEUE_SIZE - 1u - i) %
                           BREDR_LINK_QUEUE_SIZE;
        const bredr_event_t *hist = &link->queue[idx];
        uint32_t age = cur_clk - bredr_event_rx_clk_1600(hist);
        if (age > CLK6_HISTORY_CUTOFF_SLOTS)
            break;
        if (!hist->frame.has_header)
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
                                 uint32_t clkn, uint32_t rx_clk_1600)
{
    const bredr_frame_t *frame = &event->frame;
    if (!solve_uap_clock_candidates(link, frame, clkn))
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

    int best = valid[0];
    for (int i = 1; i < n; i++)
        if (clk6_distance(valid[i], hint) < clk6_distance(best, hint))
            best = valid[i];
    bredr_link_set_uap(link, uap, (uint8_t)best, rx_clk_1600);
    return 1;
}

/* --- tracking ------------------------------------------------------------ */

/* Verify the tracked clock_offset against an error-free header. A base hit
 * builds confidence and clears any drift suspicion. A +-1/+-2 hit is parked in
 * drift_candidate and applied only when the next packet misses the base
 * offset with the SAME delta; a conflicting delta clears the suspicion. A
 * packet matching nothing decays tracking_state (losing the clock at 0).
 * Returns 1 if the HEC validated on any tried offset. */
static int recover_clock_drift(bredr_link_t *link, const bredr_frame_t *frame,
                               uint32_t rx_clk_1600)
{
    static const int offsets[] = {0, 1, -1, 2, -2};
    uint8_t base = (uint8_t)((rx_clk_1600 + link->clock_offset) & 0x3Fu);

    int k = 0;
    while (k < 5 && !bredr_header_hec_ok(frame, link->uap,
                                         (uint8_t)((base + offsets[k] + 64) % 64),
                                         BREDR_HEADER_FEC_STRICT))
        k++;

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
        return 1;
    }
    if (delta != 0 && link->drift_candidate != delta)
    {
        link->drift_candidate = 0; /* conflicting evidence */
        return 1;
    }

    /* Base hit, or the same drift confirmed by a second packet. */
    link->clock_offset = (link->clock_offset + delta + 64) % 64;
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

    uint32_t rx_clk_1600 = bredr_event_rx_clk_1600(event);
    if (link->uap_valid && link->clk_known)
        return recover_clock_drift(link, &event->frame, rx_clk_1600);
    return acquire_uap_and_clock(link, event, bredr_event_clkn(event),
                                 rx_clk_1600);
}

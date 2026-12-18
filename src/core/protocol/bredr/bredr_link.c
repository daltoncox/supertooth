/**
 * @file bredr_link.c
 * @brief BR/EDR link (see bredr_link.h).
 */

#include "bredr_link.h"

#include <math.h>
#include <string.h>

#include "bredr_clock_recovery.h"
#include "bredr_codec.h"

static void types_reset(bredr_link_t *link);

/* Ring index of the @p pos-th oldest of @p fill stored events. */
static unsigned int queue_index_at(const bredr_link_t *link, unsigned int fill,
                                   unsigned int pos)
{
    return (link->queue_head + BREDR_LINK_QUEUE_SIZE - fill + pos) %
           BREDR_LINK_QUEUE_SIZE;
}

/* Insert @p event keeping start-sample order; when full, the oldest entry is
 * dropped (or the event itself, if it is older than everything stored).
 * Returns 1 when the event is the newest. */
static int queue_insert_event(bredr_link_t *link, const bredr_event_t *event)
{
    unsigned int fill = link->queue_fill;
    unsigned int insert_pos = 0u;
    while (insert_pos < fill &&
           link->queue[queue_index_at(link, fill, insert_pos)]
                   .meta.radio_start_sample_index <=
               event->meta.radio_start_sample_index)
        insert_pos++;

    int newest = (insert_pos == fill);

    if (fill == BREDR_LINK_QUEUE_SIZE)
    {
        if (insert_pos == 0u)
            return 0;
        fill--;
        insert_pos--;
    }

    /* Shift the newer entries up one slot, writing the event in place. */
    bredr_event_t carry = *event;
    for (unsigned int pos = insert_pos; pos < fill; pos++)
    {
        unsigned int idx = queue_index_at(link, fill, pos);
        bredr_event_t displaced = link->queue[idx];
        link->queue[idx] = carry;
        carry = displaced;
    }
    link->queue[link->queue_head] = carry;
    link->queue_head = (link->queue_head + 1u) % BREDR_LINK_QUEUE_SIZE;
    link->queue_fill = fill + 1u;
    return newest;
}

void bredr_link_init(bredr_link_t *link, uint32_t lap)
{
    if (!link)
        return;

    memset(link, 0, sizeof(*link));
    link->lap = lap & BREDR_LAP_MASK;
    link->tracking_state = -1;

    rssi_tracker_init(&link->combined_rssi_track);
    rssi_tracker_init(&link->central_rssi_track);
    for (unsigned int i = 0; i < BREDR_LT_ADDR_COUNT; i++)
        rssi_tracker_init(&link->peripheral_rssi_track[i]);

    bredr_recovery_reset(link);
    types_reset(link);

    if (bredr_lap_is_inquiry(link->lap))
    {
        link->uap = BREDR_DCI;
        link->uap_valid = 1;
    }
}

void bredr_link_set_uap(bredr_link_t *link, uint8_t uap,
                        uint8_t central_clk_1_6, uint32_t link_slot)
{
    if (!link)
        return;

    link->uap = uap;
    link->uap_valid = 1;
    link->clock_offset = (int)((central_clk_1_6 - link_slot) & 0x3Fu);
    /* Nearest unwrapped equivalent: the same piconet clock keeps the same
     * slot count (see clock_offset_total). */
    int step = (link->clock_offset - (int)((uint32_t)link->clock_offset_total & 0x3Fu) + 64) & 0x3F;
    link->clock_offset_total += step >= 32 ? step - 64 : step;
    link->clk_known = 1;
    link->tracking_state = 1;
    link->drift_candidate = 0;
}

uint8_t bredr_link_central_clk_1_6(const bredr_link_t *link,
                                   uint32_t link_slot)
{
    if (!link)
        return 0u;
    return (uint8_t)((link_slot + link->clock_offset) & 0x3Fu);
}

/* Receiver slot of @p event split into whole slots and the fraction, exact
 * in integers so long captures keep full precision. */
static void event_slot_parts(const bredr_event_t *event, uint64_t *whole,
                             double *frac)
{
    uint64_t rate = event->meta.radio_sample_rate_hz;
    uint64_t ticks = event->meta.radio_start_sample_index * BREDR_SLOT_CLOCK_HZ;
    *whole = ticks / rate;
    *frac = (double)(ticks % rate) / (double)rate;
}

uint32_t bredr_link_slot(const bredr_link_t *link, const bredr_event_t *event)
{
    if (!event || event->meta.radio_sample_rate_hz == 0u)
        return 0u;
    uint64_t whole;
    double frac;
    event_slot_parts(event, &whole, &frac);
    double phase = (link && link->slot_phase_valid) ? link->slot_phase : 0.0;
    return (uint32_t)(whole + (uint64_t)(int64_t)llround(frac - phase));
}

/** Phase estimate smoothing: each packet moves it 1/4 of its residual. */
#define SLOT_PHASE_GAIN 0.25
/** After this long without packets (~10 s) the old phase may have drifted
 * arbitrarily: snap to the new packet instead of smoothing. */
#define SLOT_PHASE_STALE_SLOTS 16000u

/* Fold @p event's sub-slot timing into the link's slot phase. The residual
 * is taken to the nearest piconet slot boundary (|residual| <= 0.5), so the
 * phase moves continuously and is never wrapped. */
static void slot_phase_update(bredr_link_t *link, const bredr_event_t *event,
                              uint32_t rx_clk_1600)
{
    if (event->meta.radio_sample_rate_hz == 0u)
        return;
    uint64_t whole;
    double frac;
    event_slot_parts(event, &whole, &frac);
    if (!link->slot_phase_valid)
    {
        link->slot_phase = frac;
        link->slot_phase_valid = 1;
        return;
    }
    double y = frac - link->slot_phase;
    double residual = y - (double)llround(y);
    bool stale = (uint32_t)(rx_clk_1600 - link->last_seen) > SLOT_PHASE_STALE_SLOTS;
    link->slot_phase += stale ? residual : SLOT_PHASE_GAIN * residual;
}

/* members_seen bit of the sender of @p frame read in slot @p clk6: the
 * central in even slots, the peripheral named by LT_ADDR in odd ones. */
static unsigned int member_at(const bredr_frame_t *frame, uint8_t clk6)
{
    if ((clk6 & 1u) == 0u)
        return BREDR_LINK_MEMBER_CENTRAL;
    bredr_decoded_header_t hdr;
    bredr_header_decode(frame, clk6, BREDR_HEADER_FEC_TOLERANT, &hdr);
    return 1u << (hdr.lt_addr & 0x07u);
}

/* The header's TYPE under @p clk6 agrees with the frame's signal evidence
 * (EDR verdict / payload presence; see bredr_type_fits_signal()). */
static bool type_fits_signal_at(const bredr_frame_t *frame, uint8_t clk6)
{
    bredr_decoded_header_t hdr;
    if (bredr_header_decode(frame, clk6, BREDR_HEADER_FEC_TOLERANT, &hdr) < 0)
        return true;
    return bredr_type_fits_signal(hdr.type, frame->phy, frame->payload_presence);
}

receiver_phy_t bredr_link_packet_phy(const bredr_link_t *link,
                                     receiver_phy_t signal_phy, uint8_t type)
{
    receiver_phy_t phy = bredr_phy_for_type(signal_phy, type);
    if (phy == RECEIVER_PHY_UNKNOWN && link && link->edr_seen)
        phy = bredr_edr_type_phy(type);
    return phy;
}

/* Count a header packet by PHY. With the clock locked (@p locked) the
 * header TYPE refines the signal's verdict (bredr_link_packet_phy()). */
static void count_phy(bredr_link_t *link, const bredr_frame_t *frame,
                      int locked, uint32_t slot)
{
    receiver_phy_t phy = frame->phy;
    if (locked && link->uap_valid && link->clk_known)
    {
        bredr_decoded_header_t hdr;
        uint8_t clk6 = bredr_link_central_clk_1_6(link, slot);
        if (bredr_header_decode(frame, clk6, BREDR_HEADER_FEC_TOLERANT, &hdr) >= 0 &&
            bredr_header_uap(&hdr) == link->uap)
            phy = bredr_link_packet_phy(link, phy, hdr.type);
    }

    unsigned int idx;
    switch (phy)
    {
    case RECEIVER_PHY_BR:     idx = BREDR_LINK_PHY_BR; break;
    case RECEIVER_PHY_EDR_2M: idx = BREDR_LINK_PHY_EDR_2M; break;
    case RECEIVER_PHY_EDR_3M: idx = BREDR_LINK_PHY_EDR_3M; break;
    case RECEIVER_PHY_EDR:    idx = BREDR_LINK_PHY_EDR; break;
    default:                  idx = BREDR_LINK_PHY_UNKNOWN; break;
    }
    link->phy_packets[idx]++;
    if (bredr_phy_is_edr(phy))
        link->edr_seen = 1;
}

/* --- packet types and eSCO ------------------------------------------------ */

/** Sync packets on an LT_ADDR before it is called eSCO. */
#define ESCO_MIN_PKTS 8u
/** ACL/SCO packets tolerated per this many eSCO ones (header bit errors
 * that still pass the HEC). */
#define ESCO_OTHER_RATIO 16u
/** Central SEQN changes that show eSCO's ARQ on 0x7 (EV3, not HV3). */
#define ESCO_MIN_SEQN_FLIPS 4u
/** New-payload slots needed for a Tesco estimate, and the share of them
 * that must fall on one residue. */
#define ESCO_TESCO_MIN_SLOTS 6u
#define ESCO_TESCO_SHARE_NUM 7u
#define ESCO_TESCO_SHARE_DEN 10u
/** Largest Tesco considered (Core Vol 2 Part B 8.6.3: even, <= 254). */
#define ESCO_TESCO_MAX 254u

static void types_reset(bredr_link_t *link)
{
    memset(link->type_counts, 0, sizeof(link->type_counts));
    memset(link->esco, 0, sizeof(link->esco));
    for (unsigned int lt = 0; lt < BREDR_LT_ADDR_COUNT; lt++)
        link->esco[lt].last_seqn = -1;
}

/* Largest even interval on which most stored new-payload slots share one
 * residue: eSCO instants are CLK mod Tesco = Desco. Divisors of Tesco also
 * concentrate, multiples split the samples, so the largest passing one is
 * Tesco; a retransmission taken for a new payload (its original missed) only
 * dilutes the share. */
static unsigned int estimate_tesco(const bredr_esco_track_t *e)
{
    if (e->nslots < ESCO_TESCO_MIN_SLOTS)
        return 0u;
    uint8_t count[ESCO_TESCO_MAX];
    memset(count, 0, sizeof(count));
    for (unsigned int t = ESCO_TESCO_MAX; t >= 2u; t -= 2u)
    {
        unsigned int best = 0u;
        for (unsigned int i = 0; i < e->nslots; i++)
        {
            unsigned int c = ++count[e->slots[i] % t];
            if (c > best)
                best = c;
        }
        for (unsigned int i = 0; i < e->nslots; i++)
            count[e->slots[i] % t] = 0u;
        if (best * ESCO_TESCO_SHARE_DEN >= e->nslots * ESCO_TESCO_SHARE_NUM)
            return t;
    }
    return 0u;
}

/* Record the TYPE of a header packet attributed on the tracked clock:
 * @p hdr decoded at central CLK1-6 @p clk6, link slot @p slot. */
static void count_type(bredr_link_t *link, const bredr_frame_t *frame,
                       const bredr_decoded_header_t *hdr, uint8_t clk6,
                       uint32_t slot)
{
    if (!link->types_uap_valid || link->types_uap != link->uap)
    {
        /* Typed under another UAP: their TYPEs are unknown after all. */
        for (unsigned int lt = 0; lt < BREDR_LT_ADDR_COUNT; lt++)
            for (unsigned int dir = 0; dir < 2u; dir++)
                for (unsigned int k = 0; k < BREDR_PKT_KEYS; k++)
                    link->unidentified_pkts += link->type_counts[lt][dir][k];
        types_reset(link);
        link->types_uap = link->uap;
        link->types_uap_valid = 1;
    }

    link->typed_total++;
    const uint8_t t = hdr->type & 0x0Fu;
    const unsigned int lt = hdr->lt_addr & 0x07u;
    const unsigned int dir = (clk6 & 1u) ? BREDR_DIR_TO_CENTRAL : BREDR_DIR_FROM_CENTRAL;
    const receiver_phy_t phy = bredr_link_packet_phy(link, frame->phy, t);
    const bool edr = bredr_phy_is_edr(phy) && bredr_edr_type_phy(t) != RECEIVER_PHY_BR;
    link->type_counts[lt][dir][t + (edr ? 16u : 0u)]++;

    if (lt == 0u)
        return; /* broadcast: no logical transport of its own */
    bredr_esco_track_t *e = &link->esco[lt];
    bool sync;
    switch (t)
    {
    case BREDR_PT_NULL:
    case BREDR_PT_POLL:
        return; /* neutral */
    case BREDR_PT_EV4:
    case BREDR_PT_EV5:
        e->esco_pkts++;
        sync = true;
        break;
    case BREDR_PT_HV3: /* HV3/EV3, or 3-EV3 */
        if (edr)
            e->esco_pkts++;
        else
            e->ev3_pkts++;
        sync = true;
        break;
    case BREDR_PT_HV2: /* 2-EV3 on EDR; HV2 (SCO, on the ACL LT_ADDR) else */
        sync = edr;
        if (edr)
            e->esco_pkts++;
        else
            e->other_pkts++;
        break;
    default:
        e->other_pkts++;
        sync = false;
        break;
    }
    if (!sync || dir != BREDR_DIR_FROM_CENTRAL)
        return;

    /* Central sync packet: a SEQN change marks a new payload (eSCO ARQ; a
     * retransmission repeats it). The first one seen counts as new too. */
    bool fresh = e->last_seqn < 0 || (int)hdr->seqn != e->last_seqn;
    if (e->last_seqn >= 0 && fresh)
        e->seqn_flips++;
    e->last_seqn = hdr->seqn;
    if (!fresh)
        return;
    e->slots[e->slot_head] = slot + (uint32_t)link->clock_offset_total;
    e->slot_head = (e->slot_head + 1u) % BREDR_ESCO_SLOT_RING;
    if (e->nslots < BREDR_ESCO_SLOT_RING)
        e->nslots++;
    e->tesco = estimate_tesco(e);
}

bredr_esco_state_t bredr_link_esco_state(const bredr_link_t *link,
                                         unsigned int lt, unsigned int *tesco)
{
    if (tesco)
        *tesco = 0u;
    if (!link || lt == 0u || lt >= BREDR_LT_ADDR_COUNT || !link->types_uap_valid ||
        link->types_uap != link->uap)
        return BREDR_ESCO_NONE;
    const bredr_esco_track_t *e = &link->esco[lt];
    const bool arq = e->seqn_flips >= ESCO_MIN_SEQN_FLIPS;
    const uint32_t esco = e->esco_pkts + (arq ? e->ev3_pkts : 0u);
    const uint32_t sync = e->esco_pkts + e->ev3_pkts;
    if (sync < ESCO_MIN_PKTS || e->other_pkts * ESCO_OTHER_RATIO > sync)
        return BREDR_ESCO_NONE;
    if (tesco)
        *tesco = e->tesco;
    return esco >= ESCO_MIN_PKTS ? BREDR_ESCO_YES : BREDR_ESCO_SCO_OR_ESCO;
}

static int add_packet(bredr_link_t *link, const bredr_event_t *event);

int bredr_link_add_packet(bredr_link_t *link, const bredr_event_t *event)
{
    if (!link || !event)
        return 0;
    unsigned long typed = link->typed_total;
    int newest = add_packet(link, event);
    if (event->frame.has_header && link->typed_total == typed)
        link->unidentified_pkts++;
    return newest;
}

static int add_packet(bredr_link_t *link, const bredr_event_t *event)
{

    const bredr_frame_t *frame = &event->frame;
    const rx_metadata_t *meta = &event->meta;
    uint32_t rx_clk_1600 = bredr_event_rx_clk_1600(event);

    link->total_packets++;
    packet_rate_add(&link->total_rate, rx_clk_1600 / BREDR_SLOT_CLOCK_HZ);
    int newest = queue_insert_event(link, event);
    if (link->total_packets == 1u)
        link->first_seen = rx_clk_1600;
    if (!newest)
        return 0;
    slot_phase_update(link, event, rx_clk_1600);
    link->last_seen = rx_clk_1600;
    uint32_t slot = bredr_link_slot(link, event);
    link->last_slot = slot;

    int tracked = link->uap_valid && link->clk_known && link->tracking_state > 0;
    int have_rssi = !isnan(meta->rssi_dbr);
    /* The piconet's RSSI: every member, before and after the clock is
     * tracked (per-role trackers below only take attributed packets). */
    if (have_rssi)
        rssi_tracker_add_frame(&link->combined_rssi_track, meta);

    int lock_ok = frame->has_header ? bredr_recovery_process(link, event) : 0;
    bredr_link_hop_observe(link, event, slot, lock_ok);
    if (frame->has_header)
        count_phy(link, frame, lock_ok, slot);

    /* Attribution (types, per-role RSSI) only for packets validated on an
     * already-active track (the packet that first establishes the clock is
     * not attributed). */
    if (!tracked || !lock_ok)
        return 1;

    uint8_t clk6 = bredr_link_central_clk_1_6(link, slot);
    unsigned int member = member_at(frame, clk6);
    int alias = bredr_clk6_alias(clk6);
    bool unambiguous = alias < 0;
    if (!unambiguous)
    {
        /* Aliased slot: the packet is equally valid one slot over. The two
         * readings decode to different TYPEs: when the signal (EDR verdict,
         * payload presence) agrees with exactly one, that one is right.
         * Otherwise keep the reading that names a role already heard on an
         * unambiguous slot; if both or neither do, do not attribute it. */
        unsigned int other = member_at(frame, (uint8_t)alias);
        bool fit_here = type_fits_signal_at(frame, clk6);
        bool fit_there = type_fits_signal_at(frame, (uint8_t)alias);
        bool use_there;
        if (fit_here != fit_there)
        {
            use_there = fit_there;
        }
        else
        {
            bool here = (link->members_seen & member) != 0u;
            bool there = (link->members_seen & other) != 0u;
            if (here == there)
                return 1;
            use_there = there;
        }
        if (use_there)
        {
            member = other;
            clk6 = (uint8_t)alias;
        }
    }

    bredr_decoded_header_t hdr;
    if (frame->has_header &&
        bredr_header_decode(frame, clk6, BREDR_HEADER_FEC_TOLERANT, &hdr) >= 0 &&
        bredr_header_uap(&hdr) == link->uap)
        count_type(link, frame, &hdr, clk6, slot);

    if (!have_rssi)
        return 1;
    if (unambiguous)
        link->members_seen |= (uint16_t)member;

    if (member == BREDR_LINK_MEMBER_CENTRAL)
    {
        rssi_tracker_add_frame(&link->central_rssi_track, meta);
        link->central_pkts++;
        packet_rate_add(&link->central_rate, rx_clk_1600 / BREDR_SLOT_CLOCK_HZ);
    }
    else
    {
        unsigned int lt = 0u;
        while (!(member & (1u << lt)))
            lt++;
        rssi_tracker_add_frame(&link->peripheral_rssi_track[lt], meta);
        link->peripheral_pkts[lt]++;
        packet_rate_add(&link->peripheral_rate[lt],
                        rx_clk_1600 / BREDR_SLOT_CLOCK_HZ);
    }
    return 1;
}

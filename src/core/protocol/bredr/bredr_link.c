/**
 * @file bredr_link.c
 * @brief BR/EDR link (see bredr_link.h).
 */

#include "bredr_link.h"

#include <math.h>
#include <string.h>

#include "bredr_clock_recovery.h"
#include "bredr_codec.h"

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

/* Count a header packet by PHY. With the clock locked (@p locked) the
 * header TYPE refines the signal's verdict: it fixes the EDR rate, overrides
 * EDR for always-GFSK types, and, on a link already seen using EDR, resolves
 * an ambiguous signal for an EDR-capable TYPE. */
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
        {
            phy = bredr_phy_for_type(phy, hdr.type);
            if (phy == RECEIVER_PHY_UNKNOWN && link->edr_seen)
                phy = bredr_edr_type_phy(hdr.type);
        }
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

int bredr_link_add_packet(bredr_link_t *link, const bredr_event_t *event)
{
    if (!link || !event)
        return 0;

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
    if (!tracked && have_rssi)
        rssi_tracker_add_frame(&link->combined_rssi_track, meta);

    int lock_ok = frame->has_header ? bredr_recovery_process(link, event) : 0;
    bredr_link_hop_observe(link, event, slot, lock_ok);
    if (frame->has_header)
        count_phy(link, frame, lock_ok, slot);

    /* Per-role RSSI only for packets validated on an already-active track
     * (the packet that first establishes the clock is not attributed). */
    if (!tracked || !lock_ok || !have_rssi)
        return 1;

    uint8_t clk6 = bredr_link_central_clk_1_6(link, slot);
    unsigned int member = member_at(frame, clk6);
    int alias = bredr_clk6_alias(clk6);
    if (alias < 0)
    {
        link->members_seen |= (uint16_t)member;
    }
    else
    {
        /* Aliased slot: the packet is equally valid one slot over. The two
         * readings decode to different TYPEs: when the signal (EDR verdict,
         * payload presence) agrees with exactly one, that one is right.
         * Otherwise keep the reading that names a role already heard on an
         * unambiguous slot; if both or neither do, do not attribute it. */
        unsigned int other = member_at(frame, (uint8_t)alias);
        bool fit_here = type_fits_signal_at(frame, clk6);
        bool fit_there = type_fits_signal_at(frame, (uint8_t)alias);
        if (fit_here != fit_there)
        {
            if (fit_there)
                member = other;
        }
        else
        {
            bool here = (link->members_seen & member) != 0u;
            bool there = (link->members_seen & other) != 0u;
            if (here == there)
                return 1;
            if (there)
                member = other;
        }
    }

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

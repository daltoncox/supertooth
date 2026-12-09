/**
 * @file bredr_link.h
 * @brief BR/EDR link: per-LAP packet history, clock tracking and per-role
 *        RSSI.
 *
 * A bredr_link_t is the state for one observed piconet, identified by its
 * 24-bit LAP. It keeps a ring buffer of the BREDR_LINK_QUEUE_SIZE most recent
 * events (in start-sample order) and the UAP/clock recovery state.
 *
 * Recovery (bredr_clock_recovery.c) solves the UAP and an initial CLK1-6 and
 * calls bredr_link_set_uap(), which switches the link to clock tracking. The
 * link stores no absolute central clock, only clock_offset: the central
 * CLK1-6 of a packet is (rx_clk_1600 + clock_offset) mod 64. With the clock
 * known, packets are attributed by slot parity (CLK1): even = central,
 * odd = the peripheral addressed by LT_ADDR.
 *
 * A link is about 60 KB (the ring buffer dominates): allocate it on the heap.
 *
 * Core Spec: Vol 2 Part B 1.2 (clock), 6.3 (access code), 7.4 (HEC).
 */

#ifndef BREDR_LINK_H
#define BREDR_LINK_H

#include "packet_rate.h"
#include <stddef.h>
#include <stdint.h>

#include "bredr_bitstream_decoder.h"
#include "bt_bits.h"
#include "receive_event_models.h"
#include "rssi_tracker.h"

#ifdef __cplusplus
extern "C" {
#endif

/** Packets retained in each link's ring buffer. */
#define BREDR_LINK_QUEUE_SIZE 128u

/** CLK1-6 candidates tracked during acquisition. */
#define BREDR_CLK6_CANDIDATES 64

/** Highest clock-tracking confidence (see tracking_state). */
#define BREDR_TRACKING_MAX 5

/** Receiver slot clock: 625 us/tick. */
#define BREDR_SLOT_CLOCK_HZ 1600u
/** Receiver native clock CLKN: 312.5 us/tick. */
#define BREDR_CLKN_HZ 3200u

typedef struct
{
    /* -- Identity ---------------------------------------------------------- */

    uint32_t lap;

    /** Last recovered UAP; kept after tracking is lost so device rows can
     * still show it. Check uap_valid before treating it as current. */
    uint8_t uap;
    int uap_valid;

    /* -- Clock tracking (valid once uap_valid && clk_known) ---------------- */

    int clk_known;

    /** Central CLK1-6 of any packet = (rx_clk_1600 + clock_offset) mod 64. */
    int clock_offset;

    /** Unconfirmed drift delta (+-1/+-2), 0 when none is pending. A
     * neighbouring offset that validates is only parked here; a second
     * consecutive packet with the same delta applies it to clock_offset. */
    int drift_candidate;

    /** -1: never locked; 0: lock lost, reacquire; 1..BREDR_TRACKING_MAX:
     * lock confidence. */
    int tracking_state;

    /* -- Acquisition working state (bredr_clock_recovery.c) ---------------- */

    /** Per CLK1-6 candidate: its tentative UAP, or -1 once pruned. */
    int recovery_candidates[BREDR_CLK6_CANDIDATES];
    /** clkn >> 1 of the first acquisition packet (anchors the candidates). */
    uint32_t recovery_first_pkt_time;
    int recovery_got_first_packet;

    /* -- RSSI -------------------------------------------------------------- */

    /** All packets, used before the clock is tracked. */
    rssi_tracker_t combined_rssi_track;
    /** Central transmissions (CLK1 == 0). */
    rssi_tracker_t central_rssi_track;
    /** Peripheral transmissions by LT_ADDR (0 = broadcast/unaddressed). */
    rssi_tracker_t peripheral_rssi_track[BREDR_LT_ADDR_COUNT];

    /* -- Packet history ---------------------------------------------------- */

    bredr_event_t queue[BREDR_LINK_QUEUE_SIZE];
    unsigned int queue_head; /**< next slot to write */
    unsigned int queue_fill; /**< packets stored (<= BREDR_LINK_QUEUE_SIZE) */

    unsigned long total_packets;
    unsigned long central_pkts;
    /** Roles heard on unambiguous slots (bit LT_ADDR for peripherals,
     * BREDR_LINK_MEMBER_CENTRAL for the central); resolves the aliased
     * CLK1-6 slots (see bredr_clk6_alias()). */
    uint16_t members_seen;
    unsigned long peripheral_pkts[BREDR_LT_ADDR_COUNT]; /**< by LT_ADDR */
    /** Per-second packet rates (by rx_clk_1600 second) for the same three
     * counters. */
    packet_rate_t total_rate;
    packet_rate_t central_rate;
    packet_rate_t peripheral_rate[BREDR_LT_ADDR_COUNT];

    /** rx_clk_1600 of the first / newest packet. */
    uint32_t first_seen;
    uint32_t last_seen;
} bredr_link_t;

/** members_seen bit for the central (bits 0-7 are LT_ADDRs). */
#define BREDR_LINK_MEMBER_CENTRAL (1u << 8)

/** Initialise a link for @p lap. Inquiry LAPs get the DCI as a known UAP. */
void bredr_link_init(bredr_link_t *link, uint32_t lap);

/**
 * @brief Add a received event.
 *
 * Inserts it into the ring buffer in start-sample order (dropping the oldest
 * when full). Only the newest packet drives recovery/tracking and RSSI:
 * aggregate RSSI before the clock is tracked, per-role RSSI after (for
 * packets whose HEC validates on an active track).
 *
 * @return 1 if the event is the newest in the buffer, 0 otherwise.
 */
int bredr_link_add_packet(bredr_link_t *link, const bredr_event_t *event);

/**
 * @brief Record the solved UAP and CLK1-6 and start clock tracking.
 *
 * @param central_clk_1_6  Central CLK1-6 at the packet received at
 *                         @p rx_clk_1600.
 */
void bredr_link_set_uap(bredr_link_t *link, uint8_t uap,
                        uint8_t central_clk_1_6, uint32_t rx_clk_1600);

/** Central CLK1-6 for a packet received at @p rx_clk_1600. */
uint8_t bredr_link_central_clk_1_6(const bredr_link_t *link,
                                   uint32_t rx_clk_1600);

/** Receiver slot clock (1600 Hz) at the start of @p event. */
static inline uint32_t bredr_event_rx_clk_1600(const bredr_event_t *event)
{
    return bt_sample_to_ticks(event->meta.radio_start_sample_index,
                              event->meta.radio_sample_rate_hz,
                              BREDR_SLOT_CLOCK_HZ);
}

/** Receiver CLKN (3200 Hz) at the start of @p event. */
static inline uint32_t bredr_event_clkn(const bredr_event_t *event)
{
    return bt_sample_to_ticks(event->meta.radio_start_sample_index,
                              event->meta.radio_sample_rate_hz, BREDR_CLKN_HZ);
}

#ifdef __cplusplus
}
#endif

#endif /* BREDR_LINK_H */

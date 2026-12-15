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
#include "bredr_hop.h"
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

/** A clock followed across solve windows. */
/** bredr_link_t.phy_packets indices. */
#define BREDR_LINK_PHY_BR      0u
#define BREDR_LINK_PHY_EDR_2M  1u
#define BREDR_LINK_PHY_EDR_3M  2u
#define BREDR_LINK_PHY_EDR     3u /**< EDR, rate not settled (no TYPE yet) */
#define BREDR_LINK_PHY_UNKNOWN 4u /**< signal ambiguous, TYPE not readable */
#define BREDR_LINK_PHY_COUNT   5u

/** Packet-type keys: TYPE code + 16 for its EDR (ptt=1) reading, so
 * 0x0-0xF are the basic-rate names, 0x10-0x1F the EDR ones (only the
 * EDR-capable codes occur there); see bredr_packet_key_name(). */
#define BREDR_PKT_KEYS 32u
/** Packet direction index: sent by the central / by the peripheral. */
#define BREDR_DIR_FROM_CENTRAL 0u
#define BREDR_DIR_TO_CENTRAL   1u

/** Central eSCO packets whose slots estimate Tesco (bredr_esco_track_t). */
#define BREDR_ESCO_SLOT_RING 32u

/** bredr_link_esco_state() results. */
typedef enum
{
    BREDR_ESCO_NONE = 0,     /**< no evidence, or ACL/SCO traffic */
    BREDR_ESCO_YES = 1,      /**< an eSCO logical transport */
    BREDR_ESCO_SCO_OR_ESCO = 2 /**< only HV3/EV3 (0x7, basic rate) with no
                                    ARQ seen: SCO or eSCO, undetermined */
} bredr_esco_state_t;

/** Per-LT_ADDR evidence for an eSCO logical transport. */
typedef struct
{
    uint32_t esco_pkts;   /**< eSCO-only TYPEs (EV4/EV5, EDR 2/3-EV3/EV5) */
    uint32_t ev3_pkts;    /**< 0x7 at basic rate: HV3 or EV3 */
    uint32_t other_pkts;  /**< ACL or SCO-only TYPEs (DM1, DH*, HV1, ...) */
    uint32_t seqn_flips;  /**< central sync packets whose SEQN changed */
    int      last_seqn;   /**< SEQN of the central's newest sync packet; -1 none */
    /** Piconet slot counts of the central's new-payload sync packets. */
    uint32_t slots[BREDR_ESCO_SLOT_RING];
    unsigned int nslots;  /**< stored (<= ring size) */
    unsigned int slot_head;
    unsigned int tesco;   /**< estimated interval in slots; 0 = unknown */
} bredr_esco_track_t;

typedef struct
{
    uint32_t base; /**< CLK27-1 = base + p */
    int chain;     /**< consecutive windows it was near-best in */
    long hits;     /**< its basic hits over the chain */
    long rival;    /**< best rival hypothesis' hits over the same windows */
} bredr_hop_track_t;

#define BREDR_HOP_TRACKS BREDR_HOP_TOP

/** One hop-search hypothesis: a UAP and the offset from link slots to its
 * piconet slot count (p = link slot + off; 0 for the tracked clock, whose
 * offset is applied when the packet is recorded), with the clocks it is
 * following. */
typedef struct
{
    uint8_t uap;
    uint8_t off;
    int ntrack;
    bredr_hop_track_t track[BREDR_HOP_TRACKS];
} bredr_hop_hyp_t;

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

    /** Central CLK1-6 of any packet = (link slot + clock_offset) mod 64,
     * where the link slot is bredr_link_slot(). */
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
    /** Per CLK1-6 candidate: packets whose signal (EDR verdict / payload
     *  presence) contradicted the TYPE it decodes; pruned at
     *  BREDR_SIGNAL_STRIKES (bredr_clock_recovery.c). */
    uint8_t recovery_strikes[BREDR_CLK6_CANDIDATES];
    /** Link slot of the first acquisition packet (anchors the candidates). */
    uint32_t recovery_first_pkt_time;
    int recovery_got_first_packet;

    /* -- RSSI -------------------------------------------------------------- */

    /** All packets of the piconet, tracked clock or not. */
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
    /** Header packets by PHY (index BREDR_LINK_PHY_*): the signal's verdict,
     * refined by the header TYPE once the clock is tracked. */
    unsigned long phy_packets[BREDR_LINK_PHY_COUNT];
    /** An EDR packet was seen: the ACL link runs with LMP ptt=1, so an
     * EDR-capable TYPE whose signal was ambiguous is EDR too. */
    int edr_seen;
    /** Roles heard on unambiguous slots (bit LT_ADDR for peripherals,
     * BREDR_LINK_MEMBER_CENTRAL for the central); resolves the aliased
     * CLK1-6 slots (see bredr_clk6_alias()). */
    uint16_t members_seen;
    unsigned long peripheral_pkts[BREDR_LT_ADDR_COUNT]; /**< by LT_ADDR */
    /** Header packets by TYPE (bredr_packet_key_name() keys), counted on a
     * tracked clock: [LT_ADDR][BREDR_DIR_*][key]. A central packet counts
     * under the LT_ADDR it addresses (0 = broadcast). */
    uint32_t type_counts[BREDR_LT_ADDR_COUNT][2][BREDR_PKT_KEYS];
    /** eSCO evidence per LT_ADDR. */
    bredr_esco_track_t esco[BREDR_LT_ADDR_COUNT];
    /** Packets counted in type_counts so far (never reset). */
    unsigned long typed_total;
    /** Header packets whose TYPE is unknown: received before the clock was
     * tracked (the header cannot be dewhitened yet), failing the tracked
     * clock, or on an ambiguous aliased slot; plus packets typed under a UAP
     * that was later replaced. */
    unsigned long unidentified_pkts;
    /** UAP the type counters belong to (cleared when it changes). */
    uint8_t types_uap;
    int types_uap_valid;
    /** Per-second packet rates (by rx_clk_1600 second) for the same three
     * counters. */
    packet_rate_t total_rate;
    packet_rate_t central_rate;
    packet_rate_t peripheral_rate[BREDR_LT_ADDR_COUNT];

    /** rx_clk_1600 of the first / newest packet. */
    uint32_t first_seen;
    uint32_t last_seen;

    /* -- Slot phase -------------------------------------------------------- */

    /** Where this piconet's slot boundaries fall on the receiver's slot grid,
     * in slots: packets start at receiver slot ~ k + slot_phase. Kept
     * unwrapped (it may leave [0,1)) so the link slot count follows the
     * piconet's slots continuously as the two clocks drift. */
    double slot_phase;
    int slot_phase_valid;
    /** Link slot (bredr_link_slot()) of the newest packet. */
    uint32_t last_slot;

    /* -- Hop sequence: full clock and AFH map (bredr_hop.h) ---------------- */

    /** clock_offset without the mod 64: moves by the same drift deltas and
     * re-acquisition picks the nearest equivalent, so the piconet slot
     * count p = link slot + clock_offset_total stays continuous. */
    int32_t clock_offset_total;
    int hop_state;          /**< bredr_hop_state_t */
    uint32_t hop_gen;       /**< bumped when queued windows become invalid */
    int hop_job_pending;    /**< a window is being solved */
    int hop_window_tracked; /**< current window: 1 tracked clock, 0 UAP candidates */
    int hop_nobs;
    bredr_hop_obs_t hop_obs[BREDR_HOP_WINDOW];
    int hop_nhyp;
    bredr_hop_hyp_t hop_hyp[BREDR_HOP_MAX_HYP];
    /** LOCKED: CLK27-1 of piconet slot p is hop_base + p. */
    uint32_t hop_base;
    bredr_hop_addr_t hop_addr;
    int hop_uap_solved; /**< the UAP was chosen by hop evidence */
    /** No hop analysis on this link: it is one of our own adapters'
     * piconets (set by the registry), whose clock we never need to solve. */
    int hop_disabled;
    /** LOCKED verification: packets and basic hits in the current window,
     * and consecutive windows with (almost) no hits. */
    int hop_ver_n, hop_ver_hits, hop_ver_bad;
    /** LOCKED re-solve: windows skipped since the last one, and consecutive
     * re-solves that did not find the locked clock among the near-best. */
    int hop_recheck_skip, hop_recheck_bad;
    uint32_t hop_last_central_p;
    uint8_t hop_last_central_slots; /**< its length (0 = unknown) */
    int hop_last_central_valid;
    /** AFH evidence: link slot of the newest reading that the channel is
     * used / unused (0 = none). */
    uint32_t afh_used_at[BREDR_HOP_CHANNELS];
    uint32_t afh_unused_at[BREDR_HOP_CHANNELS];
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
 * @brief Link slot of @p event: its receiver slot, rounded relative to the
 * link's slot phase rather than to the receiver's own slot grid.
 *
 * Every clock computation for a link (acquisition, tracking, history,
 * role attribution, display decode) uses this one mapping. Packets start
 * close to the piconet's slot boundaries, so rounding at the phase keeps
 * them ~half a slot from a rounding edge; rounding the plain receiver time
 * flips a packet between neighbouring slots whenever the two clocks'
 * relative phase drifts onto an edge. Before the first packet the phase is
 * 0 (plain rounding).
 */
uint32_t bredr_link_slot(const bredr_link_t *link, const bredr_event_t *event);

/**
 * @brief Record the solved UAP and CLK1-6 and start clock tracking.
 *
 * @param central_clk_1_6  Central CLK1-6 of the packet at link slot
 *                         @p link_slot.
 */
void bredr_link_set_uap(bredr_link_t *link, uint8_t uap,
                        uint8_t central_clk_1_6, uint32_t link_slot);

/** Central CLK1-6 at link slot @p link_slot (see bredr_link_slot()). */
uint8_t bredr_link_central_clk_1_6(const bredr_link_t *link,
                                   uint32_t link_slot);

/**
 * @brief PHY of a header packet: the signal's verdict reconciled with the
 * decoded TYPE (bredr_phy_for_type()); on a link already seen using EDR an
 * ambiguous verdict for an EDR-capable TYPE is EDR too.
 */
receiver_phy_t bredr_link_packet_phy(const bredr_link_t *link,
                                     receiver_phy_t signal_phy, uint8_t type);

/**
 * @brief Whether LT_ADDR @p lt carries an eSCO logical transport.
 *
 * eSCO has its own LT_ADDR and only sync TYPEs (EV3/EV4/EV5 and their EDR
 * forms) plus NULL/POLL on it; ACL, and SCO (HV packets on the device's ACL
 * LT_ADDR), use the others. @p tesco (optional) receives the estimated
 * interval in slots, 0 when unknown.
 */
bredr_esco_state_t bredr_link_esco_state(const bredr_link_t *link,
                                         unsigned int lt, unsigned int *tesco);

/* ---- hop sequence (bredr_hop_link.c) ------------------------------------ */

/** AFH evidence older than this (link slots, ~30 s) no longer counts. */
#define BREDR_AFH_MAX_AGE_SLOTS 48000u

/** Forget hop solving state (keeps AFH evidence). */
void bredr_link_hop_reset(bredr_link_t *link);

/**
 * Feed the newest packet (after clock recovery has run on it) to hop
 * analysis: verify it against a locked clock, or add it to the window being
 * collected. @p lock_ok is bredr_recovery_process()'s result.
 */
void bredr_link_hop_observe(bredr_link_t *link, const bredr_event_t *event,
                            uint32_t slot, int lock_ok);

/** Hand out a full window for solving (one at a time per link). Returns 1
 * and fills @p job when one is ready. */
int bredr_link_hop_take_job(bredr_link_t *link, bredr_hop_job_t *job);

/** Apply a solved window (stale windows are ignored). May lock the full
 * clock, and for an unresolved UAP choose it and start clock tracking. */
void bredr_link_hop_apply(bredr_link_t *link, const bredr_hop_job_t *job);

/** CLK27-1 of the newest packet's slot; 0 if the full clock is not locked. */
int bredr_link_clk27(const bredr_link_t *link, uint32_t *clk27_1);

/** AFH map as of the newest packet (BREDR_AFH_* per channel); returns the
 * number of channels known to be used. Channels the receiver does not cover
 * (@p visible[ch] == 0) are always BREDR_AFH_UNKNOWN: they cannot be heard,
 * so nothing is reported about them. @p visible NULL = all channels. */
int bredr_link_afh_map(const bredr_link_t *link,
                       const uint8_t visible[BREDR_HOP_CHANNELS],
                       uint8_t map[BREDR_HOP_CHANNELS]);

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

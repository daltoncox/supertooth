/**
 * @file bredr_channel_processor.h
 * @brief One BR/EDR RF channel: demodulate, frame, and submit decoded events.
 */
#ifndef BREDR_CHANNEL_PROCESSOR_H
#define BREDR_CHANNEL_PROCESSOR_H

#include <complex.h>
#include <stdbool.h>
#include <stdint.h>

#include "bredr_bitstream_decoder.h"
#include "channel_rx.h"
#include "edr_detect.h"

#ifdef __cplusplus
extern "C" {
#endif

#define BREDR_SESSION_MAX_CHANNELS 79u

/** Per-session BR/EDR channel settings. */
typedef struct {
    uint8_t  max_ac_errors;      /**< sync-word bit errors accepted */
    bool     lap_filter_enabled; /**< only submit frames with this LAP */
    uint32_t lap_filter;
} bredr_channel_config_t;

typedef struct {
    channel_rx_t rx;
    uint16_t     rf_channel_index;
    bool         lap_filter_enabled;
    uint32_t     lap_filter;

    bredr_bitstream_decoder_t decoder;
    bredr_status_t prev_state;

    /* RSSI measured over the access code at detection time, consumed when the
     * packet completes. The decoder cannot know the true packet length (the
     * header is whitened until CLK1-6 is recovered) and only completes after
     * a fixed maximum-length body, so averaging at completion time would
     * dilute short packets with up to 5 slots of post-packet channel content.
     * The access code is constant-envelope GFSK for every packet type, so an
     * AC-span window at detect time measures the same quantity per packet. */
    float pending_rssi_dbr;

    /* Absolute radio-sample index of the current packet's header start,
     * latched when its access code is detected and consumed when the packet
     * completes.
     *
     * Timestamping at completion would place the stamp a fixed ~3 ms after
     * the header -- plus any wall-clock holes from RF blocks dropped under
     * load that the collection spanned. Clock recovery compares the header
     * against the central clock derived from this stamp, so a hole-shifted
     * stamp validates at the wrong CLK1-6 and actively decays the lock:
     * drops would not just remove packets, they would poison the survivors.
     * Latching at the access code keeps the header-to-stamp distance fixed
     * (68 us) regardless of downstream drops. */
    uint64_t pending_header_radio;
    bool     pending_header_valid;

    /* Trailing edge of the previously processed block, so an access code
     * straddling a block boundary can still be located. */
    uint64_t prev_block_end_radio;
    bool     has_prev_block;

    /* EDR detection: the samples from the header end are captured (across
     * blocks while they stay contiguous) and classified once the capture
     * is full; the result tags the frame when it completes. The decoder
     * always collects a maximum-length body, so the classification is long
     * done by then. edr_ref_power is the access code's mean |x|^2. */
    float complex  edr_buf[EDR_DETECT_CAPTURE_SAMPLES];
    unsigned int   edr_fill;      /**< samples in edr_buf */
    bool           edr_capturing; /**< more samples wanted */
    float          edr_ref_power;
    receiver_phy_t pending_phy;
    uint8_t        pending_presence; /**< edr_payload_presence_t */
} bredr_channel_processor_t;

/** proc->rx.reader must be configured by the channelizer service first.
 *  Events go to @p out (bredr_event_t items). Returns 0 / -1. */
int  bredr_channel_processor_init(bredr_channel_processor_t *proc,
                                  uint16_t rf_channel_index,
                                  const bredr_channel_config_t *cfg,
                                  collector_t *out, bool debug);

void bredr_channel_processor_destroy(bredr_channel_processor_t *proc);

/** Demodulate one gathered stream (as returned by sample_reader_next):
 *  @p samples holds @p count contiguous 2 Msps samples, @p base_radio is
 *  the block's RF-domain base. */
void bredr_channel_processor_process_stream(bredr_channel_processor_t *proc,
                                            const float complex *samples,
                                            unsigned int count,
                                            uint64_t base_radio);

#ifdef __cplusplus
}
#endif

#endif /* BREDR_CHANNEL_PROCESSOR_H */

/**
 * @file ble_channel_processor.h
 * @brief One BLE RF channel: demodulate, frame, and submit decoded events.
 */
#ifndef BLE_CHANNEL_PROCESSOR_H
#define BLE_CHANNEL_PROCESSOR_H

#include <complex.h>
#include <stdbool.h>
#include <stdint.h>

#include "ble_bitstream_decoder.h"
#include "channel_rx.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Max LE RF channels per session: the full 40-channel band (80 Msps staged
 * over 4 lanes on wideband-capable devices; HackRF stays at 10). */
#define BLE_SESSION_MAX_CHANNELS BLE_RF_CHANNEL_COUNT

typedef struct {
    channel_rx_t rx;
    uint16_t     rf_channel_index;

    ble_bitstream_decoder_t decoder;
    ble_status_t prev_state;

    /** Decimated-sample index where the current packet's preamble search
     *  first matched (RSSI window start). */
    uint64_t pkt_start_decim;
    bool     has_pkt_start;
} ble_channel_processor_t;

/** proc->rx.reader must be configured by the channelizer service first.
 *  Events go to @p out (ble_event_t items). Returns 0 / -1. */
int ble_channel_processor_init(ble_channel_processor_t *proc,
                               uint16_t rf_channel_index,
                               collector_t *out, bool debug);

void ble_channel_processor_destroy(ble_channel_processor_t *proc);

/** Demodulate one gathered stream (as returned by sample_reader_next):
 *  @p samples holds @p count contiguous 2 Msps samples, @p base_radio is
 *  the block's RF-domain base. */
void ble_channel_processor_process_stream(ble_channel_processor_t *proc,
                                          const float complex *samples,
                                          unsigned int count,
                                          uint64_t base_radio);

#ifdef __cplusplus
}
#endif

#endif /* BLE_CHANNEL_PROCESSOR_H */

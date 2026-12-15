/**
 * @file channel_rx.h
 * @brief State and helpers shared by the BLE and BR/EDR channel processors.
 *
 * A channel processor turns one channelizer output stream (2 Msps, 2 samples
 * per symbol; BLE readers may run at 4 Msps for LE 2M) into decoded events: GFSK-demodulate, push bits through the
 * protocol's bitstream decoder, and submit each completed frame with its
 * receive metadata to the protocol's collector.
 */
#ifndef CHANNEL_RX_H
#define CHANNEL_RX_H

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

#include "channelizer_bank.h"
#include "collector.h"
#include "gfsk_demod.h"
#include "receive_event_models.h"
#include "sample_dispatcher.h"

#ifdef __cplusplus
extern "C" {
#endif

/** Decimated samples per symbol on every channel stream. */
#define CHANNEL_RX_SAMPLES_PER_SYMBOL 2u

_Static_assert(CHANNEL_RX_SAMPLES_PER_SYMBOL == GFSK_DEMOD_SAMPLES_PER_SYMBOL,
               "channel stream rate must match the GFSK demodulator");

/** Debug: blocks per channel announced on stderr at start-up. */
#define CHANNEL_RX_DEBUG_BLOCKS 4u

typedef struct
{
    /** Configured by the channelizer service before channel_rx_init(). */
    sample_reader_t reader;

    gfsk_demod_t demod;
    unsigned int decimation; /**< RF samples per decimated sample */
    unsigned int rate_hz;    /**< stream rate (decimated samples/s) */
    uint32_t     center_hz;  /**< RF centre of the stream */
    float        rssi_cal_db;

    collector_t *out;        /**< destination of decoded events */
    /** Ordered-collector tags (exhaustive replay): this processor's source
     *  index and the RF base of the block being processed. */
    uint32_t     source;
    uint64_t     epoch;
    bool         debug;
    unsigned int debug_blocks_seen;
} channel_rx_t;

/** Wire the demodulator and cache the reader's stream scalars. The reader
 *  must already be configured (it is not reset here). Returns 0 / -1. */
static inline int channel_rx_init(channel_rx_t *rx, collector_t *out, bool debug)
{
    if (rx->reader.view_stride == 0u)
        return -1;
    gfsk_demod_init(&rx->demod);
    rx->decimation  = rx->reader.view_decimation;
    rx->rate_hz     = rx->reader.view_rate_hz ? rx->reader.view_rate_hz
                                              : CHANNELIZER_BANK_OUTPUT_RATE_HZ;
    rx->center_hz   = rx->reader.view_center_hz;
    rx->rssi_cal_db = rx->reader.view_rssi_cal_db;
    rx->out = out;
    rx->debug = debug;
    rx->debug_blocks_seen = 0u;
    return 0;
}

/** Submit a decoded event (RF sample index @p key) to the collector,
 *  tagged for ordered mode (see collector_set_ordered()). */
static inline int channel_rx_submit(channel_rx_t *rx, const void *event,
                                    uint64_t key)
{
    return collector_submit_ordered(rx->out, event, rx->source, rx->epoch, key);
}

/** Pre-channelization sample rate of the source radio. */
static inline uint32_t channel_rx_radio_rate_hz(const channel_rx_t *rx)
{
    return rx->decimation * rx->rate_hz;
}

/** RF-domain sample index of decimated sample @p decim_index of a block
 *  whose first sample sits at RF index @p base_radio. */
static inline uint64_t channel_rx_radio_index(const channel_rx_t *rx,
                                              uint64_t base_radio,
                                              uint64_t decim_index)
{
    return base_radio + decim_index * (uint64_t)rx->decimation;
}

static inline rx_metadata_t channel_rx_metadata(const channel_rx_t *rx,
                                                uint64_t radio_index,
                                                uint16_t channel_index,
                                                float rssi_dbr)
{
    rx_metadata_t meta = {
        .source_id = 0u,
        .radio_start_sample_index = radio_index,
        .radio_sample_rate_hz = channel_rx_radio_rate_hz(rx),
        .center_frequency_hz = rx->center_hz,
        .channel_index = channel_index,
        .rssi_dbr = rssi_dbr + rx->rssi_cal_db,
    };
    return meta;
}

/** Debug trace of the first few blocks a channel receives. */
static inline void channel_rx_debug_block(channel_rx_t *rx, const char *tag,
                                          unsigned int channel,
                                          unsigned int count)
{
    if (rx->debug && rx->debug_blocks_seen < CHANNEL_RX_DEBUG_BLOCKS)
        fprintf(stderr, "[%s ch=%u] block #%u: samples=%u\n", tag, channel,
                rx->debug_blocks_seen, count);
    rx->debug_blocks_seen++;
}

#ifdef __cplusplus
}
#endif

#endif /* CHANNEL_RX_H */

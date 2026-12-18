/**
 * @file ble_channel_processor.h
 * @brief One LE RF channel: GFSK demod -> bitstream decoder -> collector.
 *
 * A processor runs one "lane" per symbol rate it decodes:
 *  - the 1 Msym/s lane (2 samples/symbol at 2 Msps): the LE 1M framer
 *    and/or the LE Coded receiver, which reads the same demodulator's soft
 *    symbols (Coded is 1 Msym/s GFSK too), and
 *  - the LE 2M lane (2 samples/symbol at 4 Msps). On a 4 Msps reader
 *    (BLE-only 2 MHz grid with channelizer ble_full_rate) it reads the
 *    stream directly; on a 2 Msps reader of 1 MHz bins (hybrid) it reads a
 *    4 Msps stream rebuilt from this bin and its two neighbours of the same
 *    block (dsp/bin_synth.h).
 * At 4 Msps the 1M lane reads every other sample, exactly the samples the
 * reader would have gathered at 2 Msps, so 1M output is bit-identical with
 * or without the 2M lane; on 1 MHz bins the 1M and Coded lanes keep reading
 * the bin itself.
 */
#ifndef BLE_CHANNEL_PROCESSOR_H
#define BLE_CHANNEL_PROCESSOR_H

#include <complex.h>
#include <stdbool.h>
#include <stdint.h>

#include "ble_bitstream_decoder.h"
#include "ble_coded_decoder.h"
#include "bin_synth.h"
#include "channel_rx.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Max LE RF channels per session: the full 40-channel band. */
#define BLE_SESSION_MAX_CHANNELS BLE_RF_CHANNEL_COUNT

/** Symbols of per-symbol quality history a lane keeps: covers the longest
 *  frame (preamble + AA + 260 PDU/CRC bytes) back to its preamble. */
#define BLE_LANE_QRING 4096u

/** One symbol-rate lane: its own demodulator and framer. */
typedef struct {
    bool enabled;
    bool framer;                /**< run the bit framer (off: Coded only) */
    gfsk_demod_t demod;
    ble_bitstream_decoder_t decoder;
    ble_status_t prev_state;
    unsigned int decimation;    /**< RF samples per lane sample, times dec_div */
    unsigned int dec_div;       /**< 2 when the lane rate is not a whole
                                     divisor of the RF rate (synthesized 2M) */

    /** Lane-sample index where the current packet's preamble search
     *  first matched (RSSI window start). */
    uint64_t pkt_start_decim;
    bool     has_pkt_start;

    /** |soft| of each decoder bit, indexed by the decoder's bit count
     *  modulo BLE_LANE_QRING (frame quality over preamble + AA). */
    float q_soft[BLE_LANE_QRING];
} ble_lane_t;

typedef struct {
    channel_rx_t rx;
    uint16_t     rf_channel_index;

    ble_lane_t lane_1m;
    ble_lane_t lane_2m;

    /** LE Coded receiver on lane_1m's soft symbols. */
    bool coded_enabled;
    ble_coded_decoder_t coded;
    ble_status_t coded_prev;
    uint64_t coded_start_decim;
    bool coded_has_start;

    /** Reader runs at 4 Msps: the 1M lane gathers every other sample. */
    bool full_rate;
    float complex *gather;
    size_t gather_cap;

    /** 2 Msps reader of 1 MHz bins: the 2M lane runs on bins k-1..k+1
     *  rebuilt at 4 Msps into wide[]. */
    bool synth_2m;
    bin_synth_t synth;
    float complex *wide;
} ble_channel_processor_t;

/** Wire the lanes for @p phys (LE_PHY_MASK_*; 0 means LE 1M only) on top
 *  of the already configured reader. LE 2M needs a 4 Msps reader or a
 *  stride-1 view of a block with neighbour bins (1 MHz grid). */
int ble_channel_processor_init(ble_channel_processor_t *proc,
                               uint16_t rf_channel_index,
                               collector_t *out, bool debug,
                               unsigned int phys);

void ble_channel_processor_destroy(ble_channel_processor_t *proc);

void ble_channel_processor_process_stream(ble_channel_processor_t *proc,
                                          const float complex *samples,
                                          unsigned int count,
                                          uint64_t base_radio);

#ifdef __cplusplus
}
#endif

#endif /* BLE_CHANNEL_PROCESSOR_H */

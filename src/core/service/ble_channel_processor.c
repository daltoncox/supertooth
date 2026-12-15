#include "ble_channel_processor.h"

#include <stdlib.h>
#include <string.h>

#include "ble_codec.h"
#include "rssi_measurements.h"

static void lane_init(ble_lane_t *lane, uint8_t channel_number,
                      receiver_phy_t phy, unsigned int decimation)
{
    memset(lane, 0, sizeof(*lane));
    lane->enabled = true;
    gfsk_demod_init(&lane->demod);
    ble_bitstream_decoder_init_phy(&lane->decoder, channel_number, phy);
    lane->prev_state = BLE_SEARCHING;
    lane->decimation = decimation;
}

int ble_channel_processor_init(ble_channel_processor_t *proc,
                               uint16_t rf_channel_index,
                               collector_t *out, bool debug,
                               unsigned int phys)
{
    if (!proc || rf_channel_index >= BLE_RF_CHANNEL_COUNT)
        return -1;
    if (channel_rx_init(&proc->rx, out, debug) != 0)
        return -1;
    if (phys == 0u)
        phys = LE_PHY_MASK_1M;

    proc->rf_channel_index = rf_channel_index;
    const uint8_t chan = ble_channel_number_for_rf(rf_channel_index);
    proc->full_rate = proc->rx.rate_hz == 2u * CHANNELIZER_BANK_OUTPUT_RATE_HZ;
    proc->gather = NULL;
    proc->gather_cap = 0u;
    memset(&proc->lane_1m, 0, sizeof(proc->lane_1m));
    memset(&proc->lane_2m, 0, sizeof(proc->lane_2m));

    const unsigned int dec_1m = proc->full_rate ? 2u * proc->rx.decimation
                                                : proc->rx.decimation;
    if (phys & LE_PHY_MASK_1M)
        lane_init(&proc->lane_1m, chan, RECEIVER_PHY_LE_1M, dec_1m);
    if ((phys & LE_PHY_MASK_2M) && proc->full_rate)
        lane_init(&proc->lane_2m, chan, RECEIVER_PHY_LE_2M, proc->rx.decimation);

    if (proc->full_rate && proc->lane_1m.enabled)
    {
        unsigned int M = proc->rx.reader.view_M ? proc->rx.reader.view_M : 1u;
        proc->gather_cap = SAMPLE_BLOCK_SAMPLE_CAPACITY / M / 2u + 16u;
        proc->gather = malloc(proc->gather_cap * sizeof(*proc->gather));
        if (!proc->gather)
            return -1;
    }
    return 0;
}

void ble_channel_processor_destroy(ble_channel_processor_t *proc)
{
    if (!proc) return;
    sample_reader_destroy(&proc->rx.reader);
    free(proc->gather);
    memset(proc, 0, sizeof(*proc));
}

/* The lane's decoder completed a frame on lane sample @p end_sample of the
 * current block. Measure its RSSI and submit it. */
static void lane_emit(ble_channel_processor_t *proc, ble_lane_t *lane,
                      const float complex *samples, unsigned int count,
                      uint64_t base_radio, unsigned int end_sample)
{
    ble_event_t event;
    if (ble_bitstream_decoder_get_frame(&lane->decoder, &event.frame) != 0)
        return;

    /* RSSI averages the packet's samples still in this block: from the
     * detected packet start to the end of the current symbol, skipping the
     * demodulator group delay at the packet head. */
    unsigned int start = 0u;
    unsigned int end = 0u;
    if (lane->has_pkt_start)
    {
        uint64_t block_start_decim = base_radio / lane->decimation;
        if (lane->pkt_start_decim > block_start_decim)
            start = (unsigned int)(lane->pkt_start_decim - block_start_decim);
        end = end_sample + GFSK_DEMOD_SAMPLES_PER_SYMBOL;
        if (end > count)
            end = count;
        if (end > start + RSSI_DEMOD_DELAY_SAMPLES)
            start += RSSI_DEMOD_DELAY_SAMPLES;
    }

    uint64_t radio_index = base_radio + (uint64_t)end_sample * lane->decimation;
    event.meta = channel_rx_metadata(
        &proc->rx, radio_index,
        ble_channel_number_for_rf(proc->rf_channel_index),
        rssi_window_dbr(samples, start, end));
    channel_rx_submit(&proc->rx, &event, radio_index);
}

/* Demodulate @p count lane samples (2 per symbol) through @p lane. */
static void lane_process(ble_channel_processor_t *proc, ble_lane_t *lane,
                         const float complex *samples, unsigned int count,
                         uint64_t base_radio)
{
    const uint64_t block_start_decim = base_radio / lane->decimation;
    const unsigned int num_bits = count / GFSK_DEMOD_SAMPLES_PER_SYMBOL;
    /* Demodulate a chunk at a time (bit scratch on the stack), then walk
     * its bits through the decoder. */
    uint8_t bits[GFSK_DEMOD_CHUNK_SYMBOLS];
    for (unsigned int s0 = 0u; s0 < num_bits; s0 += GFSK_DEMOD_CHUNK_SYMBOLS)
    {
        unsigned int n = num_bits - s0;
        if (n > GFSK_DEMOD_CHUNK_SYMBOLS)
            n = GFSK_DEMOD_CHUNK_SYMBOLS;
        gfsk_demod_execute(&lane->demod,
                           &samples[s0 * GFSK_DEMOD_SAMPLES_PER_SYMBOL], n, bits);

        for (unsigned int j = 0u; j < n; j++)
        {
            unsigned int sample = (s0 + j) * GFSK_DEMOD_SAMPLES_PER_SYMBOL;
            ble_status_t status =
                ble_bitstream_decoder_push_bit(&lane->decoder, bits[j]);

            if (lane->prev_state == BLE_SEARCHING && status != BLE_SEARCHING)
            {
                lane->pkt_start_decim = block_start_decim + sample;
                lane->has_pkt_start = true;
            }
            lane->prev_state = status;

            if (status == BLE_VALID_PACKET)
                lane_emit(proc, lane, samples, count, base_radio, sample);
        }
    }
}

void ble_channel_processor_process_stream(ble_channel_processor_t *proc,
                                          const float complex *samples,
                                          unsigned int count,
                                          uint64_t base_radio)
{
    channel_rx_debug_block(&proc->rx, "ble_proc", proc->rf_channel_index, count);

    if (proc->lane_1m.enabled)
    {
        if (proc->full_rate)
        {
            /* Every other sample from 0: what a stride-2 reader gathers. */
            unsigned int n = 0u;
            for (unsigned int k = 0u; k < count && n < proc->gather_cap; k += 2u)
                proc->gather[n++] = samples[k];
            lane_process(proc, &proc->lane_1m, proc->gather, n, base_radio);
        }
        else
            lane_process(proc, &proc->lane_1m, samples, count, base_radio);
    }
    if (proc->lane_2m.enabled)
        lane_process(proc, &proc->lane_2m, samples, count, base_radio);
}

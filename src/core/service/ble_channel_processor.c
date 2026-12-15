#include "ble_channel_processor.h"

#include <string.h>

#include "ble_codec.h"
#include "rssi_measurements.h"

int ble_channel_processor_init(ble_channel_processor_t *proc,
                               uint16_t rf_channel_index,
                               collector_t *out, bool debug)
{
    if (!proc || rf_channel_index >= BLE_RF_CHANNEL_COUNT)
        return -1;
    if (channel_rx_init(&proc->rx, out, debug) != 0)
        return -1;

    proc->rf_channel_index = rf_channel_index;
    ble_bitstream_decoder_init(&proc->decoder,
                               ble_channel_number_for_rf(rf_channel_index));
    proc->prev_state      = BLE_SEARCHING;
    proc->pkt_start_decim = 0u;
    proc->has_pkt_start   = false;
    return 0;
}

void ble_channel_processor_destroy(ble_channel_processor_t *proc)
{
    if (!proc) return;
    sample_reader_destroy(&proc->rx.reader);
    memset(proc, 0, sizeof(*proc));
}

/* The decoder completed a frame on decimated sample @p end_sample of the
 * current block. Measure its RSSI and submit it. */
static void ble_channel_emit(ble_channel_processor_t *proc,
                             const float complex *samples,
                             unsigned int count, uint64_t base_radio,
                             unsigned int end_sample)
{
    ble_event_t event;
    if (ble_bitstream_decoder_get_frame(&proc->decoder, &event.frame) != 0)
        return;

    /* RSSI averages the packet's samples still in this block: from the
     * detected packet start to the end of the current symbol, skipping the
     * demodulator group delay at the packet head. */
    unsigned int start = 0u;
    unsigned int end = 0u;
    if (proc->has_pkt_start)
    {
        uint64_t block_start_decim = base_radio / proc->rx.decimation;
        if (proc->pkt_start_decim > block_start_decim)
            start = (unsigned int)(proc->pkt_start_decim - block_start_decim);
        end = end_sample + CHANNEL_RX_SAMPLES_PER_SYMBOL;
        if (end > count)
            end = count;
        if (end > start + RSSI_DEMOD_DELAY_SAMPLES)
            start += RSSI_DEMOD_DELAY_SAMPLES;
    }

    event.meta = channel_rx_metadata(
        &proc->rx, channel_rx_radio_index(&proc->rx, base_radio, end_sample),
        ble_channel_number_for_rf(proc->rf_channel_index),
        rssi_window_dbr(samples, start, end));
    channel_rx_submit(&proc->rx, &event, event.meta.radio_start_sample_index);
}

void ble_channel_processor_process_stream(ble_channel_processor_t *proc,
                                          const float complex *samples,
                                          unsigned int count,
                                          uint64_t base_radio)
{
    channel_rx_debug_block(&proc->rx, "ble_proc", proc->rf_channel_index, count);

    const uint64_t block_start_decim = base_radio / proc->rx.decimation;
    const unsigned int num_bits = count / CHANNEL_RX_SAMPLES_PER_SYMBOL;
    /* Demodulate a chunk at a time (bit scratch on the stack), then walk
     * its bits through the decoder. */
    uint8_t bits[GFSK_DEMOD_CHUNK_SYMBOLS];
    for (unsigned int s0 = 0u; s0 < num_bits; s0 += GFSK_DEMOD_CHUNK_SYMBOLS)
    {
        unsigned int n = num_bits - s0;
        if (n > GFSK_DEMOD_CHUNK_SYMBOLS)
            n = GFSK_DEMOD_CHUNK_SYMBOLS;
        gfsk_demod_execute(&proc->rx.demod,
                           &samples[s0 * CHANNEL_RX_SAMPLES_PER_SYMBOL], n, bits);

        for (unsigned int j = 0u; j < n; j++)
        {
            unsigned int sample = (s0 + j) * CHANNEL_RX_SAMPLES_PER_SYMBOL;
            ble_status_t status = ble_bitstream_decoder_push_bit(&proc->decoder, bits[j]);

            if (proc->prev_state == BLE_SEARCHING && status != BLE_SEARCHING)
            {
                proc->pkt_start_decim = block_start_decim + sample;
                proc->has_pkt_start = true;
            }
            proc->prev_state = status;

            if (status == BLE_VALID_PACKET)
                ble_channel_emit(proc, samples, count, base_radio, sample);
        }
    }
}

#include "ble_channel_processor.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "ble_codec.h"
#include "rssi_measurements.h"

static void lane_init(ble_lane_t *lane, uint8_t channel_number,
                      receiver_phy_t phy, unsigned int decimation)
{
    memset(lane, 0, sizeof(*lane));
    lane->enabled = true;
    lane->framer = true;
    gfsk_demod_init(&lane->demod);
    ble_bitstream_decoder_init_phy(&lane->decoder, channel_number, phy);
    lane->prev_state = BLE_SEARCHING;
    lane->decimation = decimation;
    lane->dec_div = 1u;
}

/* Fill @p f's quality fields from @p lane's ring: the preamble + AA
 * symbols, which end at decoder bit f->aa_end_bit. Left invalid when they
 * have already left the ring. */
static void lane_fill_quality(const ble_lane_t *lane, ble_frame_t *f)
{
    const uint64_t w = (uint64_t)lane->decoder.pre_bits + BLE_AA_BITS;
    const uint64_t now = lane->decoder.bits_in;
    if (f->aa_end_bit < w || f->aa_end_bit > now ||
        now - (f->aa_end_bit - w) > BLE_LANE_QRING)
        return;

    float s1 = 0.0f, s2 = 0.0f;
    for (uint64_t b = f->aa_end_bit - w; b < f->aa_end_bit; b++)
    {
        const float a = lane->q_soft[b % BLE_LANE_QRING];
        s1 += a;
        s2 += a * a;
    }
    const float mean = s1 / (float)w;
    const float var = s2 / (float)w - mean * mean;
    f->dev = mean;
    f->dev_cv = mean > 0.0f ? sqrtf(var > 0.0f ? var : 0.0f) / mean : 0.0f;
    f->quality_valid = 1u;
}

/* Lane-sample index of RF sample @p radio, and RF sample of lane sample
 * @p sample of a block starting at RF sample @p base. */
static inline uint64_t lane_index(const ble_lane_t *lane, uint64_t radio)
{
    return radio * lane->dec_div / lane->decimation;
}

static inline uint64_t lane_radio(const ble_lane_t *lane, uint64_t base,
                                  unsigned int sample)
{
    return base + (uint64_t)sample * lane->decimation / lane->dec_div;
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
    proc->coded_enabled = false;
    if (phys & (LE_PHY_MASK_1M | LE_PHY_MASK_CODED))
    {
        lane_init(&proc->lane_1m, chan, RECEIVER_PHY_LE_1M, dec_1m);
        proc->lane_1m.framer = (phys & LE_PHY_MASK_1M) != 0u;
    }
    if (phys & LE_PHY_MASK_CODED)
    {
        if (ble_coded_decoder_init(&proc->coded, chan) != 0)
            return -1;
        proc->coded_enabled = true;
        proc->coded_prev = BLE_SEARCHING;
        proc->coded_has_start = false;
    }
    proc->synth_2m = false;
    proc->wide = NULL;
    if ((phys & LE_PHY_MASK_2M) && proc->full_rate)
        lane_init(&proc->lane_2m, chan, RECEIVER_PHY_LE_2M, proc->rx.decimation);
    else if ((phys & LE_PHY_MASK_2M) && proc->rx.reader.view_stride == 1u &&
             proc->rx.reader.view_M >= 3u)
    {
        /* 1 MHz bins at 2 Msps: rebuild 4 Msps from three bins. */
        const unsigned int cap =
            SAMPLE_BLOCK_SAMPLE_CAPACITY / proc->rx.reader.view_M + 16u;
        if (bin_synth_init(&proc->synth, cap) != 0)
            return -1;
        proc->wide = malloc(2u * cap * sizeof(*proc->wide));
        if (!proc->wide)
        {
            bin_synth_free(&proc->synth);
            return -1;
        }
        lane_init(&proc->lane_2m, chan, RECEIVER_PHY_LE_2M, proc->rx.decimation);
        proc->lane_2m.dec_div = 2u;
        proc->synth_2m = true;
    }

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
    if (proc->synth_2m)
    {
        bin_synth_free(&proc->synth);
        free(proc->wide);
    }
    if (proc->coded_enabled)
        ble_coded_decoder_free(&proc->coded);
    memset(proc, 0, sizeof(*proc));
}

/* Submit @p event, a frame completed on lane sample @p end_sample of the
 * current block, with its RSSI. */
static void lane_submit(ble_channel_processor_t *proc, const ble_lane_t *lane,
                        ble_event_t *event, bool has_start,
                        uint64_t start_decim, const float complex *samples,
                        unsigned int count, uint64_t base_radio,
                        unsigned int end_sample)
{
    /* RSSI averages the packet's samples still in this block: from the
     * detected packet start to the end of the current symbol, skipping the
     * demodulator group delay at the packet head. */
    unsigned int start = 0u;
    unsigned int end = 0u;
    if (has_start)
    {
        uint64_t block_start_decim = lane_index(lane, base_radio);
        if (start_decim > block_start_decim)
            start = (unsigned int)(start_decim - block_start_decim);
        end = end_sample + GFSK_DEMOD_SAMPLES_PER_SYMBOL;
        if (end > count)
            end = count;
        if (end > start + RSSI_DEMOD_DELAY_SAMPLES)
            start += RSSI_DEMOD_DELAY_SAMPLES;
    }

    uint64_t radio_index = lane_radio(lane, base_radio, end_sample);
    event->meta = channel_rx_metadata(
        &proc->rx, radio_index,
        ble_channel_number_for_rf(proc->rf_channel_index),
        rssi_window_dbr(samples, start, end));
    channel_rx_submit(&proc->rx, event, radio_index);
}

static void lane_emit(ble_channel_processor_t *proc, ble_lane_t *lane,
                      const float complex *samples, unsigned int count,
                      uint64_t base_radio, unsigned int end_sample)
{
    ble_event_t event;
    if (ble_bitstream_decoder_get_frame(&lane->decoder, &event.frame) != 0)
        return;
    lane_fill_quality(lane, &event.frame);
    lane_submit(proc, lane, &event, lane->has_pkt_start, lane->pkt_start_decim,
                samples, count, base_radio, end_sample);
}

static void coded_emit(ble_channel_processor_t *proc,
                       const float complex *samples, unsigned int count,
                       uint64_t base_radio, unsigned int end_sample)
{
    ble_event_t event;
    while (ble_coded_decoder_get_frame(&proc->coded, &event.frame) == 0)
        lane_submit(proc, &proc->lane_1m, &event, proc->coded_has_start,
                    proc->coded_start_decim, samples, count, base_radio,
                    end_sample);
}

/* Demodulate @p count lane samples (2 per symbol) through @p lane. */
static void lane_process(ble_channel_processor_t *proc, ble_lane_t *lane,
                         const float complex *samples, unsigned int count,
                         uint64_t base_radio)
{
    const uint64_t block_start_decim = lane_index(lane, base_radio);
    const unsigned int num_bits = count / GFSK_DEMOD_SAMPLES_PER_SYMBOL;
    /* Demodulate a chunk at a time (bit scratch on the stack), then walk
     * its bits through the decoder. */
    uint8_t bits[GFSK_DEMOD_CHUNK_SYMBOLS];
    float soft[GFSK_DEMOD_CHUNK_SYMBOLS];
    const bool coded = proc->coded_enabled && lane == &proc->lane_1m;
    for (unsigned int s0 = 0u; s0 < num_bits; s0 += GFSK_DEMOD_CHUNK_SYMBOLS)
    {
        unsigned int n = num_bits - s0;
        if (n > GFSK_DEMOD_CHUNK_SYMBOLS)
            n = GFSK_DEMOD_CHUNK_SYMBOLS;
        const float complex *x = &samples[s0 * GFSK_DEMOD_SAMPLES_PER_SYMBOL];
        gfsk_demod_execute_soft(&lane->demod, x, n, bits, soft);

        if (lane->framer)
        {
            /* |soft| ring, indexed by the decoder bit each symbol becomes. */
            const uint64_t b0 = lane->decoder.bits_in;
            for (unsigned int j = 0u; j < n; j++)
                lane->q_soft[(b0 + j) % BLE_LANE_QRING] = fabsf(soft[j]);
        }

        for (unsigned int j = 0u; j < n; j++)
        {
            unsigned int sample = (s0 + j) * GFSK_DEMOD_SAMPLES_PER_SYMBOL;
            if (coded)
            {
                ble_status_t cs = ble_coded_decoder_push(&proc->coded, soft[j]);
                if (proc->coded_prev == BLE_SEARCHING && cs != BLE_SEARCHING)
                {
                    proc->coded_start_decim = block_start_decim + sample;
                    proc->coded_has_start = true;
                }
                proc->coded_prev = cs;
                if (cs == BLE_VALID_PACKET)
                {
                    coded_emit(proc, samples, count, base_radio, sample);
                    proc->coded_prev = BLE_SEARCHING;
                }
            }
            if (!lane->framer)
                continue;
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
    if (proc->lane_2m.enabled && !proc->synth_2m)
        lane_process(proc, &proc->lane_2m, samples, count, base_radio);
    else if (proc->lane_2m.enabled)
    {
        const float complex *lo = sample_reader_view_row(&proc->rx.reader, -1);
        const float complex *hi = sample_reader_view_row(&proc->rx.reader, 1);
        if (!lo || !hi || count > proc->synth.cap)
            return;
        const uint64_t frame = base_radio / proc->rx.decimation;
        if (bin_synth_execute(&proc->synth, lo, samples, hi, count, frame,
                              proc->wide) != 0)
            return;
        /* wide[n] is the band at 4 Msps sample n - BIN_SYNTH_DELAY. */
        const uint64_t delay =
            (uint64_t)BIN_SYNTH_DELAY * proc->rx.decimation / 2u;
        lane_process(proc, &proc->lane_2m, proc->wide, 2u * count,
                     base_radio > delay ? base_radio - delay : 0u);
    }
}

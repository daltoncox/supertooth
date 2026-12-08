#include "bredr_channel_processor.h"

#include <string.h>

#include "rssi_measurements.h"

/* Header-start latch offsets, in decimated samples back from / forward of
 * the sync-word start. Clock recovery is calibrated against these values.
 * Note they are the sync-word and sync+trailer lengths in *bits* (64, 68),
 * applied on the 2-samples-per-symbol grid, so the net stamp is ac_end + 4
 * samples. */
#define BREDR_SYNC_WORD_SAMPLES      64u
#define BREDR_SYNC_TO_HEADER_SAMPLES 68u

int bredr_channel_processor_init(bredr_channel_processor_t *proc,
                                 uint16_t rf_channel_index,
                                 const bredr_channel_config_t *cfg,
                                 collector_t *out, bool debug)
{
    if (!proc || !cfg)
        return -1;
    if (channel_rx_init(&proc->rx, out, debug) != 0)
        return -1;

    proc->rf_channel_index   = rf_channel_index;
    proc->lap_filter_enabled = cfg->lap_filter_enabled;
    proc->lap_filter         = cfg->lap_filter & BREDR_LAP_MASK;
    bredr_bitstream_decoder_init(&proc->decoder, cfg->max_ac_errors);

    proc->prev_state           = BREDR_SEARCHING;
    proc->pending_rssi_dbr     = RSSI_INVALID;
    proc->pending_header_radio = 0u;
    proc->pending_header_valid = false;
    proc->prev_block_end_radio = 0u;
    proc->has_prev_block       = false;
    return 0;
}

void bredr_channel_processor_destroy(bredr_channel_processor_t *proc)
{
    if (!proc) return;
    sample_reader_destroy(&proc->rx.reader);
    memset(proc, 0, sizeof(*proc));
}

/* Access-code detection completed on decimated sample @p sample: measure
 * the RSSI over the access code and latch the header-start timestamp for
 * the packet now being collected. */
static void bredr_channel_latch_access_code(bredr_channel_processor_t *proc,
                                            const float complex *samples,
                                            unsigned int count,
                                            uint64_t base_radio,
                                            unsigned int sample)
{
    /* The AC occupies the BREDR_AC_DETECT_SAMPLES samples ending one symbol
     * past @p sample. */
    unsigned int ac_end = sample + CHANNEL_RX_SAMPLES_PER_SYMBOL;
    unsigned int start = 0u, end = 0u;
    rssi_access_code_window(ac_end, BREDR_AC_DETECT_SAMPLES, count, &start, &end);
    proc->pending_rssi_dbr = rssi_window_dbr(samples, start, end);

    /* The sync word starts BREDR_SYNC_WORD_SAMPLES before ac_end; when that
     * lies in the previous block, locate it from that block's trailing edge
     * (only if the two blocks are contiguous). */
    const uint64_t decim = proc->rx.decimation;
    const uint64_t header_offset = BREDR_SYNC_TO_HEADER_SAMPLES * decim;
    if (ac_end >= BREDR_SYNC_WORD_SAMPLES)
    {
        proc->pending_header_radio =
            channel_rx_radio_index(&proc->rx, base_radio,
                                   ac_end - BREDR_SYNC_WORD_SAMPLES) +
            header_offset;
        proc->pending_header_valid = true;
    }
    else if (proc->has_prev_block && proc->prev_block_end_radio == base_radio)
    {
        proc->pending_header_radio =
            proc->prev_block_end_radio -
            (uint64_t)(BREDR_SYNC_WORD_SAMPLES - ac_end) * decim +
            header_offset;
        proc->pending_header_valid = true;
    }
    else
    {
        proc->pending_header_valid = false;
    }
}

/* The decoder completed a frame on decimated sample @p sample of the
 * current block: stamp it with the latched access-code RSSI/timestamp and
 * submit it. */
static void bredr_channel_emit(bredr_channel_processor_t *proc,
                               unsigned int count, uint64_t base_radio,
                               unsigned int sample)
{
    bredr_event_t event;
    if (bredr_bitstream_decoder_get_frame(&proc->decoder, &event.frame) != 0)
        return;

    float rssi_dbr = proc->pending_rssi_dbr;
    proc->pending_rssi_dbr = RSSI_INVALID;

    /* Prefer the latched header-start stamp (see the field docs). Without it
     * (unlocatable access code, e.g. straddling a dropped block), fall back
     * to the collection-end position. */
    uint64_t radio_index;
    if (proc->pending_header_valid)
    {
        radio_index = proc->pending_header_radio;
    }
    else
    {
        unsigned int end = sample + CHANNEL_RX_SAMPLES_PER_SYMBOL;
        if (end > count)
            end = count;
        radio_index = channel_rx_radio_index(&proc->rx, base_radio, end);
    }
    proc->pending_header_valid = false;

    event.meta = channel_rx_metadata(&proc->rx, radio_index,
                                     proc->rf_channel_index, rssi_dbr);

    if (proc->rx.debug)
    {
        const uint64_t rate = event.meta.radio_sample_rate_hz;
        uint32_t rxclk = (uint32_t)((radio_index * 1600u + rate / 2u) / rate);
        fprintf(stderr, "[timing ch=%u] abs_radio=%llu rxclk=%u\n",
                proc->rf_channel_index, (unsigned long long)radio_index, rxclk);
    }

    if (proc->lap_filter_enabled &&
        (event.frame.lap & BREDR_LAP_MASK) != proc->lap_filter)
        return;
    collector_submit(proc->rx.out, &event);
}

void bredr_channel_processor_process_stream(bredr_channel_processor_t *proc,
                                            const float complex *samples,
                                            unsigned int count,
                                            uint64_t base_radio)
{
    channel_rx_debug_block(&proc->rx, "bredr_proc", proc->rf_channel_index, count);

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
            bredr_status_t status = bredr_bitstream_decoder_push_bit(&proc->decoder, bits[j]);

            if (proc->prev_state == BREDR_SEARCHING && status != BREDR_SEARCHING)
                bredr_channel_latch_access_code(proc, samples, count, base_radio, sample);

            if (status == BREDR_ERROR)
            {
                proc->pending_rssi_dbr = RSSI_INVALID;
                proc->pending_header_valid = false;
            }
            proc->prev_state = status;

            if (status == BREDR_VALID_PACKET)
                bredr_channel_emit(proc, count, base_radio, sample);
        }
    }
    /* Remember this block's trailing edge so an access code detected at the
     * top of the next block can still be located. */
    proc->prev_block_end_radio = channel_rx_radio_index(&proc->rx, base_radio, count);
    proc->has_prev_block = true;
}

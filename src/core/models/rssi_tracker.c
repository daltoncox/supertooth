/**
 * @file rssi_tracker.c
 * @brief Implementation of the sample-ring RSSI tracker (see rssi_tracker.h).
 */

#include "rssi_tracker.h"

#include <math.h>

void rssi_tracker_init(rssi_tracker_t *tracker)
{
    if (!tracker)
        return;
    tracker->head = 0u;
    tracker->count = 0u;
}

void rssi_tracker_add(rssi_tracker_t *tracker, double time_sec, float rssi_dbr,
                      uint32_t source_id)
{
    if (!tracker)
        return;

    tracker->samples[tracker->head] = (rssi_tracker_sample_t){
        .time_sec = time_sec, .rssi_dbr = rssi_dbr, .source_id = source_id};
    tracker->head = (tracker->head + 1u) % RSSI_TRACKER_MAX_SAMPLES;
    if (tracker->count < RSSI_TRACKER_MAX_SAMPLES)
        tracker->count++;
}

void rssi_tracker_add_frame(rssi_tracker_t *tracker, const rx_metadata_t *frame)
{
    if (!frame)
        return;
    double t = frame->radio_sample_rate_hz
                   ? (double)frame->radio_start_sample_index /
                         (double)frame->radio_sample_rate_hz
                   : 0.0;
    rssi_tracker_add(tracker, t, frame->rssi_dbr, frame->source_id);
}

bool rssi_tracker_average(const rssi_tracker_t *tracker, float *out_avg_dbr)
{
    if (!tracker || !out_avg_dbr || tracker->count == 0u)
        return false;

    /* The most recent reading sets the window's end and the source. */
    size_t latest_idx = (tracker->head + RSSI_TRACKER_MAX_SAMPLES - 1u) %
                        RSSI_TRACKER_MAX_SAMPLES;
    const rssi_tracker_sample_t *latest = &tracker->samples[latest_idx];
    double cutoff_sec = latest->time_sec - (double)RSSI_TRACKER_WINDOW_SEC;

    float sum = 0.0f;
    size_t valid = 0u;

    for (size_t i = 0u; i < tracker->count; i++)
    {
        size_t idx = (tracker->head + RSSI_TRACKER_MAX_SAMPLES - 1u - i) %
                     RSSI_TRACKER_MAX_SAMPLES;
        const rssi_tracker_sample_t *sample = &tracker->samples[idx];

        if (sample->source_id != latest->source_id)
            continue;

        /* Readings arrive in time order (see header), so the first one
         * outside the window ends the scan. */
        if (sample->time_sec < cutoff_sec)
            break;

        sum += sample->rssi_dbr;
        valid++;
    }

    if (valid == 0u)
        return false;

    *out_avg_dbr = sum / (float)valid;
    return true;
}

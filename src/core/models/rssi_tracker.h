/**
 * @file rssi_tracker.h
 * @brief Sample-ring RSSI tracker with a fixed time window.
 *
 * Each tracked entity (BR/EDR connection / central / peripherals, BLE
 * advertiser / connection) owns one rssi_tracker_t that retains the last
 * RSSI_TRACKER_MAX_SAMPLES readings and reports the mean RSSI over the most
 * recent RSSI_TRACKER_WINDOW_SEC.
 *
 * Frame readings are timestamped from their sample metadata
 * (radio_start_sample_index / radio_sample_rate_hz) rather than wall clock,
 * so the window is correct under replay. Readings must be added in time
 * order. No heap allocation; safe to embed by value.
 */

#ifndef RSSI_TRACKER_H
#define RSSI_TRACKER_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "receive_event_models.h"

#ifdef __cplusplus
extern "C" {
#endif

/** Maximum number of frames retained per tracker (ring buffer depth). */
#define RSSI_TRACKER_MAX_SAMPLES 256u

/** Trailing time window, in seconds, over which the average is computed. */
#define RSSI_TRACKER_WINDOW_SEC 1.0f

/** One RSSI reading. */
typedef struct
{
    double time_sec;
    float rssi_dbr;
    uint32_t source_id; /**< receiving radio; averages use one source only */
} rssi_tracker_sample_t;

/** Fixed-depth ring of recent RSSI readings. */
typedef struct
{
    rssi_tracker_sample_t samples[RSSI_TRACKER_MAX_SAMPLES];
    size_t head;   /**< index of the next write slot */
    size_t count;  /**< readings currently stored (<= MAX_SAMPLES) */
} rssi_tracker_t;

/** Initialise an empty tracker. */
void rssi_tracker_init(rssi_tracker_t *tracker);

/** Feed one reading taken at @p time_sec. */
void rssi_tracker_add(rssi_tracker_t *tracker, double time_sec, float rssi_dbr,
                      uint32_t source_id);

/** Feed one received frame, timestamped from its sample metadata. */
void rssi_tracker_add_frame(rssi_tracker_t *tracker, const rx_metadata_t *frame);

/**
 * @brief Mean RSSI (dBr) over the trailing RSSI_TRACKER_WINDOW_SEC of
 *        readings from the latest reading's source.
 *
 * @return true if a value was written, false if the tracker is empty.
 */
bool rssi_tracker_average(const rssi_tracker_t *tracker, float *out_avg_dbr);

#ifdef __cplusplus
}
#endif

#endif /* RSSI_TRACKER_H */

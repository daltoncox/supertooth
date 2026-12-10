/**
 * @file dsp/rssi_measurements.h
 * @brief Shared receive-side RSSI measurement helpers.
 *
 * Reported RSSI is the raw mean received power over a signal window, in dBr
 * (dB relative, offset to sit in a dBm-like range). No noise floor is
 * subtracted: subtracting a noisy per-packet floor estimate amplifies tiny
 * floor fluctuations into tens of dB of packet-to-packet scatter for signals
 * near the floor, while the floor itself is at most a constant per-channel
 * offset that calibration absorbs.
 */

#ifndef RSSI_MEASUREMENTS_H
#define RSSI_MEASUREMENTS_H

#include <complex.h>
#include <math.h>

#ifdef __cplusplus
extern "C" {
#endif

/** RSSI value for "no measurement". */
#define RSSI_INVALID ((float)NAN)

/**
 * Demodulator group delay in samples: the GFSK energy for a symbol lags the
 * bit index by this many decimated samples, so that many leading samples are
 * dropped from the averaging window to sit on steady-state signal.
 */
#define RSSI_DEMOD_DELAY_SAMPLES 2u

/** dBr for a linear mean power; RSSI_INVALID when @p power <= 0. */
float rssi_from_linear_power(float power);

/** Mean linear power (|sample|^2) over [start, end); 0.0f if empty. */
float rssi_mean_linear_power(const float complex *samples,
                             unsigned int start, unsigned int end);

/**
 * RSSI of the window [start, end): its raw mean received power in dBr.
 * A decoded packet always carries real signal, so this reports the received
 * power even when it sits under the channel's noise floor. Returns
 * RSSI_INVALID only for an empty (or all-zero) window.
 */
float rssi_window_dbr(const float complex *samples,
                      unsigned int start, unsigned int end);

/**
 * Half-open sample range `[*out_start, *out_end)` covering the access code of
 * a packet whose detection completed at @p ac_end_sample (the first sample
 * AFTER the symbol whose bit matched the sync word), inside a buffer holding
 * @p available_samples samples.
 *
 * BR/EDR RSSI is measured over the access code rather than the whole packet
 * because the bitstream decoder cannot know the true packet length (the header
 * is whitened until CLK1-6 is recovered) and only signals completion after a
 * fixed maximum-length body. The access code is always GFSK (constant
 * envelope), even for EDR packets, so a fixed @p span_samples window ending at
 * detection measures the same physical quantity for every packet type.
 *
 * A packet whose access code began before this buffer reports the portion
 * that is present (start clamped to 0).
 */
void rssi_access_code_window(unsigned int ac_end_sample,
                             unsigned int span_samples,
                             unsigned int available_samples,
                             unsigned int *out_start,
                             unsigned int *out_end);

#ifdef __cplusplus
}
#endif

#endif /* RSSI_MEASUREMENTS_H */

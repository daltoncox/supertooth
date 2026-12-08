/**
 * @file dsp/rssi_measurements.c
 * @brief Shared receive-side RSSI measurement helpers.
 */

#include "rssi_measurements.h"

/* Shifts 10*log10(mean |x|^2) of the normalised channel stream into a
 * dBm-like range. */
#define RSSI_DBM_LIKE_OFFSET_DB 40.0f

float rssi_from_linear_power(float power)
{
    if (power <= 0.0f)
        return RSSI_INVALID;
    return 10.0f * log10f(power) - RSSI_DBM_LIKE_OFFSET_DB;
}

float rssi_mean_linear_power(const float complex *samples,
                             unsigned int start, unsigned int end)
{
    if (!samples || start >= end)
        return 0.0f;

    float sum_power = 0.0f;
    for (unsigned int i = start; i < end; i++)
    {
        float re = crealf(samples[i]);
        float im = cimagf(samples[i]);
        sum_power += re * re + im * im;
    }
    return sum_power / (float)(end - start);
}

float rssi_window_dbr(const float complex *samples,
                      unsigned int start, unsigned int end)
{
    return rssi_from_linear_power(rssi_mean_linear_power(samples, start, end));
}

void rssi_access_code_window(unsigned int ac_end_sample,
                             unsigned int span_samples,
                             unsigned int available_samples,
                             unsigned int *out_start,
                             unsigned int *out_end)
{
    unsigned int end = ac_end_sample;
    if (end > available_samples)
        end = available_samples;

    *out_start = (end >= span_samples) ? end - span_samples : 0u;
    *out_end   = end;
}

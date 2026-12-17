/**
 * @file radio_backend.h
 * @brief Internal per-device backend interface behind radio_common.
 *
 * Each compiled-in backend (hackrf.c, bladerf.c, birriasdr.c, file.c) exports one ops
 * table; radio_common.c dispatches through it. Backends return their native
 * status codes (0 = success); radio_common maps them to RADIO_* codes.
 */
#ifndef RADIO_BACKEND_H
#define RADIO_BACKEND_H

#include <complex.h>
#include <stdatomic.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "radio_common.h"

typedef struct
{
    const char *name;          /**< type name ("hackrf", "bladerf", "file") */
    bool        live;          /**< real hardware (enumerable, realtime) */
    uint32_t    max_rate_hz;   /**< highest sample rate the session may use */
    int         not_found;     /**< native "no such device" status */

    int  (*open)(void **out_impl, const char *device_id,
                 sample_dispatcher_t *dispatcher, int debug_enabled);
    int  (*configure)(void *impl, const radio_stream_config_t *config);
    int  (*start_rx)(void *impl);
    int  (*stop_rx)(void *impl);
    void (*close)(void *impl);

    /** Optional (NULL = never finishes / no replay mode / not enumerable). */
    bool (*is_finished)(void *impl);
    void (*set_replay_mode)(void *impl, int exhaustive);
    int  (*list_devices)(char ***out_identifiers, size_t *out_count);
    /** NULL = any rate up to max_rate_hz. */
    bool (*rate_supported)(uint32_t rate_hz);
    /** NULL = the radio cannot report device-side gaps. */
    uint64_t (*gap_count)(void *impl);
} radio_backend_ops_t;

/** Convert @p n samples of a backend's native buffer, starting at sample
 *  @p first, into @p dst. */
typedef void (*radio_convert_fn)(float complex *dst, const void *src,
                                 unsigned int first, unsigned int n);

/**
 * Push @p num_samples of a live stream into @p dispatcher in
 * SAMPLE_BLOCK_RADIO_CHUNK_SAMPLES blocks (see sample_dispatcher.h), so every
 * backend degrades identically under overload. Block bases come from
 * @p *clock, which advances by every sample, including dropped ones: when
 * the pool is exhausted the rest of the buffer is dropped but its duration
 * still advances the clock that downstream rx_clk_1600/CLKN derive from.
 *
 * @param stop  checked before each block (NULL = never stop early)
 * @return 0, or -1 when @p stop was raised mid-push.
 */
int radio_push_live(sample_dispatcher_t *dispatcher, uint64_t *clock,
                    const void *src, unsigned int num_samples,
                    radio_convert_fn convert,
                    const _Atomic unsigned int *stop, int debug_enabled);

/** Signed 8-bit interleaved I/Q (HackRF, bladeRF SC8_Q7) to [-1, 1). */
static inline void radio_convert_iq8(float complex *dst, const void *src,
                                     unsigned int first, unsigned int n)
{
    const int8_t *s = (const int8_t *)src + 2u * first;
    for (unsigned int i = 0u; i < n; i++)
        dst[i] = s[2u * i] / 128.0f + (s[2u * i + 1u] / 128.0f) * _Complex_I;
}

/** Growable identifier list used by backends' list_devices(). */
typedef struct
{
    char  **ids;
    size_t  count;
    size_t  cap;
} radio_id_list_t;

/** Append a copy of @p id. Returns 0 / -1 (out of memory). */
int  radio_id_list_push(radio_id_list_t *list, const char *id);
/** Hand the list to list_devices() outputs (NULL / 0 when empty). */
void radio_id_list_take(radio_id_list_t *list, char ***out_ids, size_t *out_count);
/** Free everything (error paths). */
void radio_id_list_discard(radio_id_list_t *list);

#if HAVE_HACKRF
extern const radio_backend_ops_t hackrf_backend_ops;
#endif
#if HAVE_BLADERF
extern const radio_backend_ops_t bladerf_backend_ops;
#endif
#if HAVE_BIRRIASDR
extern const radio_backend_ops_t birriasdr_backend_ops;
#endif
extern const radio_backend_ops_t file_backend_ops;

/** Record (and print to stderr) why an open/configure/start failed; see
 *  radio_last_error(). printf-style. */
void radio_set_last_error(const char *fmt, ...)
#if defined(__GNUC__)
    __attribute__((format(printf, 1, 2)))
#endif
    ;

#endif /* RADIO_BACKEND_H */

/**
 * @file service/channelizer_service.h
 * @brief Single wideband polyphase channelizer, time-sliced across worker
 *        threads: owns the DSP objects, the output dispatcher and all
 *        service threads.
 *
 * One PFB (M = Fs / grid bins, e.g. 80 at 80 Msps) covers the whole capture
 * span. No single core can run it at 80 Msps, so the work is split in time,
 * not in frequency (see dsp/channelizer_slice.h): every slice of the stream
 * is independent given a short history, so N workers each process different
 * slices of the same bank and the result is bit-identical to a serial bank.
 *
 *   radio dispatcher
 *        |  (one reader)
 *     feeder thread      cuts the RF stream into frame-aligned slices,
 *        |               attaches each slice's priming history, retains the
 *        |               RF block (zero copy), numbers the slices
 *     work queue         bounded; live mode drops when full, exhaustive
 *        |               (file replay) blocks the feeder
 *     N worker threads   each: reset bank, prime from history, run the
 *        |               slice's frames, transpose them channel-major
 *        |               into an output block
 *     committer thread   pushes finished output blocks in slice order
 *        |
 *     out dispatcher     channel-major blocks out[bin*frames + frame];
 *                        one configured reader per channel
 *
 * The committer is the single producer on the output dispatcher, so the
 * dispatcher's single-producer assumptions hold. The grid-residual premix
 * (an LO between channel centres) is folded into the workers with a phase
 * derived from the absolute sample index, so it too is slice-independent.
 *
 * The service hands the session configured readers (one next() call yields
 * the channel's contiguous stream); the session builds channel processors
 * around them and never touches bins, strides, or gather buffers.
 * 2 MHz bins are BLE-only (power saver): a 2 MHz request with an odd bin
 * count transparently falls back to the 1 MHz grid.
 */

#ifndef CHANNELIZER_SERVICE_H
#define CHANNELIZER_SERVICE_H

#include <stdatomic.h>
#include <stddef.h>
#include <stdint.h>

#include "sample_dispatcher.h"

#ifdef __cplusplus
extern "C" {
#endif

/** Highest wideband rate the service plans (matches the radio ceiling). */
#define CHANNELIZER_SERVICE_MAX_RATE_HZ 80000000u

/** Upper bound on slice workers. */
#define CHANNELIZER_SERVICE_MAX_WORKERS 8u

/** Auto worker count targets this much input rate per worker (a worker
 *  sustains roughly 25-30 Msps on a modern core; this leaves headroom). */
#define CHANNELIZER_SERVICE_AUTO_WORKER_RATE_HZ 16000000u

/** Slices in flight per worker (queued + running + awaiting commit),
 *  plus a fixed extra. Bounded so retained RF / output blocks stay well
 *  inside the 64-block dispatcher pools. */
#define CHANNELIZER_SERVICE_SLICES_PER_WORKER 2u
#define CHANNELIZER_SERVICE_SLICES_EXTRA 2u
#define CHANNELIZER_SERVICE_MAX_SLICES \
    (CHANNELIZER_SERVICE_MAX_WORKERS * CHANNELIZER_SERVICE_SLICES_PER_WORKER + \
     CHANNELIZER_SERVICE_SLICES_EXTRA)

/** Output blocks always carry a whole multiple of this many frames (except
 *  for the unreachable tail of a stream segment). The channel processors
 *  demodulate block by block and drop a trailing partial symbol, so a block
 *  must hold a whole number of 2-sample symbols after the BLE-only stride-2
 *  gather: 2 samples per symbol x stride 2 = 4 frames. Odd-sized blocks
 *  would slip the symbol clock by a sample at every block boundary. */
#define CHANNELIZER_SERVICE_FRAME_GROUP 4u

/** BR/EDR channel count ceiling (band limit, 0..78). */
#define CHANNELIZER_SERVICE_MAX_BREDR_CHANNELS 79u

/** BLE RF channel count ceiling (0..39). */
#define CHANNELIZER_SERVICE_MAX_BLE_CHANNELS 40u

typedef struct
{
    unsigned int sample_rate_hz; /**< wideband input rate (Fs) */
    uint32_t     lo_hz;          /**< physical radio LO */
    uint32_t     grid_hz;        /**< 1 MHz, or 2 MHz (BLE-only; falls back if odd) */
    unsigned int m;              /**< prototype semi-length (0 = default) */
    float        as;             /**< stop-band attenuation (0 = default) */
    unsigned int workers;        /**< slice workers (0 = auto from Fs and cores) */
    int          debug;
    int          exhaustive;     /**< backpressure instead of drops (file replay) */
    /** 2 MHz grid only: hand BLE readers every frame (4 Msps, 2 samples
     *  per LE 2M symbol) instead of every 2nd (2 Msps). */
    int          ble_full_rate;
    _Atomic unsigned int *shutdown; /**< stop flag (e.g. the session's); raised by stop() */
} channelizer_service_config_t;

typedef struct channelizer_service channelizer_service_t;

/* --------------------------------------------------------------------------
 * Static planning helpers (no state)
 * -------------------------------------------------------------------------- */

/**
 * Bin count for a wideband rate + grid: M = Fs / grid, which must be even
 * and >= 2, with Fs a whole number of MHz no higher than
 * CHANNELIZER_SERVICE_MAX_RATE_HZ.
 * @return 0 on success (M written), -1 when unsupported.
 */
int channelizer_service_plan(unsigned int sample_rate_hz,
                              uint32_t grid_hz,
                              unsigned int *M_out);

/** Worker count for @p sample_rate_hz: @p requested when nonzero, else about
 *  one per CHANNELIZER_SERVICE_AUTO_WORKER_RATE_HZ capped by online cores;
 *  always in [1, CHANNELIZER_SERVICE_MAX_WORKERS]. */
unsigned int channelizer_service_worker_count_for(unsigned int sample_rate_hz,
                                                   unsigned int requested);

/** Nonzero when @p C is a supported BR/EDR channel count (79 = "all":
 *  full band at 80 Msps). The set is the window widths the CLI/GUI offer:
 *  2..20 (even), 24,28,32,36,40,42,48,54,60,64,72, and 79. */
int channelizer_service_valid_bredr_count(unsigned int C);

/**
 * Largest supported BR/EDR count <= @p C (floored, min 0 when none).
 * Requests >= 79 snap to 79 ("all", 80 Msps). Used by CLIs/GUI to snap a
 * requested count down to something tuneable.
 */
unsigned int channelizer_service_snap_bredr_count(unsigned int C);

/**
 * Nonzero when a @p Fs sample rate is channelizable at @p grid (applies the
 * 2 MHz -> 1 MHz fallback rule: true if either grid works).
 */
int channelizer_service_valid_sample_rate(unsigned int sample_rate_hz,
                                           uint32_t grid_hz);

/* --------------------------------------------------------------------------
 * Object API
 * -------------------------------------------------------------------------- */

/**
 * Build the service: plans the bank, allocates the output dispatcher and
 * slice pool, inits one DSP object per worker, registers the RF reader,
 * precomputes descriptors. Spawns no threads (see start). @p rf is
 * borrowed. @return the service, or NULL on failure.
 */
channelizer_service_t *channelizer_service_create(sample_dispatcher_t *rf,
                                                  const channelizer_service_config_t *cfg);
/** Stop (if running) and free a service; NULL-safe. Channel readers must
 *  be destroyed first. */
void channelizer_service_free(channelizer_service_t *s);

/** Spawn feeder, worker and committer threads. @return 0 on success. */
int channelizer_service_start(channelizer_service_t *s);

/** Stop (signal + join) service threads and release in-flight blocks.
 *  Idempotent. */
void channelizer_service_stop(channelizer_service_t *s);

/** Wake internal waiters (called by the owner's stop path). */
void channelizer_service_signal(channelizer_service_t *s);

/** Worker thread count (0 when uninitialised). */
unsigned int channelizer_service_worker_count(const channelizer_service_t *s);

/** PFB bin count, and the channel grid in use (after the BLE-only 2 MHz ->
 *  1 MHz fallback). */
unsigned int channelizer_service_bins(const channelizer_service_t *s);
uint32_t     channelizer_service_grid_hz(const channelizer_service_t *s);

/** Owned output (PFB -> channel workers) dispatcher, or NULL. */
sample_dispatcher_t *channelizer_service_out(const channelizer_service_t *s);

/** Slices dropped because the work queue was full (live mode only). */
unsigned long channelizer_service_work_dropped(const channelizer_service_t *s);

/** Channel counts available for processor fan-out. */
size_t channelizer_service_get_bredr_count(const channelizer_service_t *s);
size_t channelizer_service_get_ble_count(const channelizer_service_t *s);

/** BR/EDR channel number (0..78) / LE RF index (0..39) of descriptor
 *  @p idx, or -1 on a bad index. */
int channelizer_service_bredr_channel(const channelizer_service_t *s, size_t idx);
int channelizer_service_ble_rf(const channelizer_service_t *s, size_t idx);

/**
 * Register + configure @p reader (caller-owned storage, e.g. embedded in a
 * channel processor) for channel @p idx: attaches it to the output
 * dispatcher and applies the channel view. Returns 0 on success, -1 on bad
 * index/args or scratch exhaustion (reader left raw; caller destroys it).
 * Readers must be destroyed before the service (dispatcher teardown).
 */
int channelizer_service_bredr_reader_init(channelizer_service_t *s,
                                          size_t idx,
                                          sample_reader_t *reader);
int channelizer_service_ble_reader_init(channelizer_service_t *s,
                                        size_t idx,
                                        sample_reader_t *reader);

#ifdef __cplusplus
}
#endif

#endif /* CHANNELIZER_SERVICE_H */

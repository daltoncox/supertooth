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

#include <complex.h>
#include <pthread.h>
#include <stdatomic.h>
#include <stdint.h>
#include <stdlib.h>

#include "channelizer_bank.h"
#include "channelizer_slice.h"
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

/**
 * @internal Channel descriptor. Service-internal: built once per tune into
 * the tables below and never exposed — consumers receive configured readers
 * (see channelizer_service_*_reader_init) instead of these.
 */
typedef struct
{
    sample_dispatcher_t *dispatcher; /**< owning out-dispatcher (service-owned) */
    unsigned int  bin;               /**< bin index within the PFB */
    unsigned int  M;                 /**< PFB bin count */
    unsigned int  stride;            /**< frames skipped per sample (grid/1MHz) */
    unsigned int  input_decimation;  /**< end-to-end RF->demod decimation (M2*stride) */
    uint32_t      center_hz;         /**< RF centre of this channel */
    float         rssi_cal_db;       /**< CHANNELIZER_BANK_RSSI_CAL_DB */
} channelizer_channel_t;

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
    const _Atomic unsigned int *shutdown; /**< stop flag (e.g. session's) */
} channelizer_service_config_t;

typedef struct channelizer_service channelizer_service_t;

/** @internal One slice in flight (queued, running, or awaiting commit). */
typedef struct
{
    sample_block_t      *rf;      /**< retained RF block (NULL when free) */
    const float complex *in;      /**< slice samples inside @c rf */
    size_t               n;       /**< slice length */
    float complex       *hist;    /**< priming + pending history (owned) */
    size_t               hist_n;  /**< history length (frame-aligned start) */
    uint64_t             hist_base; /**< absolute radio index of hist[0] */
    unsigned int         prime_frames; /**< leading frames that only prime */
    unsigned int         emit_frames;  /**< frames to output (multiple of the group) */
    uint64_t             out_base;     /**< radio index of the first emitted frame */
    uint64_t             seq;     /**< commit order */
    sample_block_t      *outblk;  /**< finished output (NULL: none / dropped) */
    int                  done;    /**< worker finished, awaiting commit */
} channelizer_slice_job_t;

struct channelizer_service
{
    channelizer_service_config_t cfg;

    unsigned int M;            /**< PFB bins */
    unsigned int M2;           /**< M / 2: input samples per frame */
    uint32_t     grid_actual_hz; /**< grid after 2 MHz -> 1 MHz fallback */
    uint32_t     lo_eff_hz;    /**< grid-aligned LO (bin 0 centre) */
    unsigned int workers;      /**< slice worker threads */
    unsigned int hist_frames;  /**< priming frames per slice (>= 4*m) */
    size_t       max_slice;    /**< max new samples per slice (fits one out block) */
    size_t       max_hist;     /**< history buffer capacity (samples) */

    sample_dispatcher_t *rf;   /**< borrowed RF dispatcher (not owned) */
    sample_dispatcher_t *out;  /**< owned output dispatcher */
    sample_reader_t      rf_reader;

    channelizer_slice_t  slice_dsp[CHANNELIZER_SERVICE_MAX_WORKERS];
    /* Per-worker frame-major staging block: the slice runs into it and the
     * worker then transposes it channel-major into the output block, once,
     * so every channel reader gets a contiguous run instead of striding
     * the whole block (which, across ~119 readers, was cache-bound). */
    float complex       *xpose[CHANNELIZER_SERVICE_MAX_WORKERS];

    /* Feeder state (feeder thread only). */
    float complex *tail;       /**< last tail_cap samples of the segment */
    size_t         tail_cap;
    size_t         tail_n;
    uint64_t       seg_pos;    /**< samples since the current segment start */
    uint64_t       seg_base;   /**< radio index of the segment's first sample */
    uint64_t       emitted;    /**< frames emitted (or dropped) this segment */
    uint64_t       expected_base; /**< next contiguous radio index */
    int            have_segment;

    /* Slice pool + ordering, all under @c mu. */
    pthread_mutex_t mu;
    pthread_cond_t  work_cv;   /**< ready queue non-empty / shutdown */
    pthread_cond_t  space_cv;  /**< a slot was freed */
    pthread_cond_t  commit_cv; /**< a slice finished / issued */
    pthread_mutex_t out_mu;    /**< serialises output-pool acquire */
    channelizer_slice_job_t jobs[CHANNELIZER_SERVICE_MAX_SLICES];
    unsigned int    job_count;
    unsigned int    free_stack[CHANNELIZER_SERVICE_MAX_SLICES];
    unsigned int    free_n;
    unsigned int    ready[CHANNELIZER_SERVICE_MAX_SLICES];
    unsigned int    ready_head, ready_n;
    unsigned int    seq_slot[CHANNELIZER_SERVICE_MAX_SLICES];
    uint64_t        issue_seq; /**< next sequence to hand out */
    uint64_t        next_commit; /**< next sequence to push */
    _Atomic unsigned long work_dropped; /**< slices the queue could not take */

    /* Precomputed descriptors for every channel inside the span. */
    channelizer_channel_t bredr_desc[CHANNELIZER_SERVICE_MAX_BREDR_CHANNELS];
    size_t                bredr_count;
    channelizer_channel_t ble_desc[CHANNELIZER_SERVICE_MAX_BLE_CHANNELS];
    size_t                ble_count;

    /* Threads (service-owned): feeder, workers, committer. */
    pthread_t feeder_thread;
    pthread_t committer_thread;
    pthread_t worker_threads[CHANNELIZER_SERVICE_MAX_WORKERS];
    struct {
        channelizer_service_t *svc;
        unsigned int index;
    } worker_ctx[CHANNELIZER_SERVICE_MAX_WORKERS];
    unsigned int threads_started; /**< workers started (feeder/committer flagged below) */
    int       feeder_started;
    int       committer_started;
    int       running;
    int       sync_live;       /**< mutexes/conds initialised */
    int       reader_live;
    int       dsps_live;
};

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
 * borrowed. @return 0 on success, -1 on failure.
 */
int  channelizer_service_init(channelizer_service_t *s,
                               sample_dispatcher_t *rf,
                               const channelizer_service_config_t *cfg);
void channelizer_service_destroy(channelizer_service_t *s);

/** Spawn feeder, worker and committer threads. @return 0 on success. */
int channelizer_service_start(channelizer_service_t *s);

/** Stop (signal + join) service threads and release in-flight blocks.
 *  Idempotent. */
void channelizer_service_stop(channelizer_service_t *s);

/** Wake internal waiters (called by the owner's stop path). */
void channelizer_service_signal(channelizer_service_t *s);

/** Total owned dispatchers (always 1: the output dispatcher; 0 when
 *  uninitialised). */
size_t channelizer_service_dispatcher_count(const channelizer_service_t *s);

/** Owned dispatcher by index [0, count). */
sample_dispatcher_t *channelizer_service_dispatcher_at(
    const channelizer_service_t *s, size_t i);

/** Worker thread count (0 when uninitialised). */
unsigned int channelizer_service_worker_count(const channelizer_service_t *s);

/** Owned output (PFB -> channel workers) dispatcher, or NULL. */
sample_dispatcher_t *channelizer_service_out(const channelizer_service_t *s);

/** Slices dropped because the work queue was full (live mode only). */
unsigned long channelizer_service_work_dropped(const channelizer_service_t *s);

/** Channel counts available for processor fan-out. */
size_t channelizer_service_get_bredr_count(const channelizer_service_t *s);
size_t channelizer_service_get_ble_count(const channelizer_service_t *s);

/** RF centre of channel @p idx (0 on bad index — never a valid centre). */
uint32_t channelizer_service_bredr_center(const channelizer_service_t *s,
                                          size_t idx);
uint32_t channelizer_service_ble_center(const channelizer_service_t *s,
                                        size_t idx);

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

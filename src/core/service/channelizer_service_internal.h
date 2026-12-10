/**
 * @file service/channelizer_service_internal.h
 * @brief Private layout of the channelizer service, for its implementation
 *        and white-box tests only. Everything else uses channelizer_service.h.
 */
#ifndef CHANNELIZER_SERVICE_INTERNAL_H
#define CHANNELIZER_SERVICE_INTERNAL_H

#include <complex.h>
#include <pthread.h>

#include "channelizer_bank.h"
#include "channelizer_service.h"
#include "channelizer_slice.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @internal Channel descriptor. Service-internal: built once per tune into
 * the tables below and never exposed — consumers receive configured readers
 * (see channelizer_service_*_reader_init) instead of these.
 */
typedef struct
{
    unsigned int  index;             /**< BR/EDR channel or LE RF index */
    unsigned int  bin;               /**< bin index within the PFB */
    unsigned int  M;                 /**< PFB bin count */
    unsigned int  stride;            /**< frames skipped per sample (grid/1MHz) */
    unsigned int  input_decimation;  /**< end-to-end RF->demod decimation (M2*stride) */
    uint32_t      center_hz;         /**< RF centre of this channel */
    float         rssi_cal_db;       /**< CHANNELIZER_BANK_RSSI_CAL_DB */
} channelizer_channel_t;

/** @internal Start argument of one PFB slice worker thread. */
typedef struct
{
    channelizer_service_t *svc;
    unsigned int index;
} channelizer_worker_ctx_t;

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
    channelizer_worker_ctx_t worker_ctx[CHANNELIZER_SERVICE_MAX_WORKERS];
    unsigned int threads_started; /**< workers started (feeder/committer flagged below) */
    int       feeder_started;
    int       committer_started;
    int       running;
    int       sync_live;       /**< mutexes/conds initialised */
    int       reader_live;
    unsigned int dsp_count;    /**< slice_dsp[] entries initialised */
};

/** In-place init / destroy (create/free wrap these). */
int  channelizer_service_init(channelizer_service_t *s,
                               sample_dispatcher_t *rf,
                               const channelizer_service_config_t *cfg);
void channelizer_service_destroy(channelizer_service_t *s);

#ifdef __cplusplus
}
#endif

#endif /* CHANNELIZER_SERVICE_INTERNAL_H */

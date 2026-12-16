#ifndef SAMPLE_DISPATCHER_H
#define SAMPLE_DISPATCHER_H

#include <complex.h>
#include <pthread.h>
#include <stdint.h>

#define SAMPLE_BLOCK_SAMPLE_CAPACITY 262144u
/* RF-producer chunk size: every radio backend (HackRF, file replay, and any
 * future radio) must push RF input in blocks of at most this many samples.
 * Under overload the RF queues stay full and loss degenerates into
 * alternating survive/hole runs of one RF block; 131072-sample (6.5 ms)
 * holes swallow whole multi-slot packets *and* their ARQ retries together
 * while 65536-sample (3.3 ms) holes give retries an independent chance in
 * the next survivor run (measured ~3.5x better BR/EDR header decode on
 * identical samples). Keep producers uniform so no backend degrades worse
 * than the others. Must stay <= SAMPLE_BLOCK_SAMPLE_CAPACITY. */
#define SAMPLE_BLOCK_RADIO_CHUNK_SAMPLES 65536u
#define SAMPLE_READER_QUEUE_CAPACITY 8u
/* Worst-case fan-out: 79 BR/EDR channel workers + 40 BLE channel workers
 * all reading the channelizer's single output dispatcher in a full-span
 * session (the RF dispatcher has just the channelizer feeder). Headroom
 * above the maximum so a future channel never fails init silently. */
#define SAMPLE_DISPATCHER_READER_CAPACITY 128u
#define SAMPLE_DISPATCHER_BLOCK_CAPACITY 64u

typedef struct sample_block
{
    float complex samples[SAMPLE_BLOCK_SAMPLE_CAPACITY];
    unsigned int num_samples;
    uint64_t block_base_sample;
    _Atomic unsigned int refcount;
} sample_block_t;

typedef struct
{
    sample_block_t *ring[SAMPLE_READER_QUEUE_CAPACITY];
    unsigned int write_idx;
    unsigned int read_idx;
    unsigned int count;
    pthread_mutex_t mutex;
    pthread_cond_t cv;
    unsigned long dropped_blocks;

    /* Optional channel view. view_stride == 0 means raw mode: next()
     * hands out pool blocks directly (zero copy). Otherwise the blocks are
     * channelizer output in channel-major layout -- frames = num_samples /
     * view_M, channel b's frames contiguous at samples[b * frames] -- and
     * next() returns bin view_bin's row: in place at stride 1 (zero copy),
     * or every view_stride-th frame gathered into view_scratch. */
    unsigned int  view_bin;        /* channel (row) index in the block */
    unsigned int  view_M;          /* channels (rows) per block */
    unsigned int  view_stride;     /* frames per output sample; 0 = raw */
    unsigned int  view_decimation; /* end-to-end RF->demod decimation */
    unsigned int  view_rate_hz;    /* output stream rate (2 Msps) */
    uint32_t      view_center_hz;  /* RF centre of this stream */
    float         view_rssi_cal_db;
    float complex *view_scratch;   /* gather buffer (stride > 1 only) */
    size_t         view_cap;
    sample_block_t *view_held;     /* checked-out block, auto-released */
} sample_reader_t;

typedef struct
{
    sample_block_t blocks[SAMPLE_DISPATCHER_BLOCK_CAPACITY];
    unsigned int next_block_idx;
    sample_reader_t *readers[SAMPLE_DISPATCHER_READER_CAPACITY];
    unsigned int reader_count;
    unsigned long dropped_blocks;
} sample_dispatcher_t;

void sample_block_release(sample_block_t *block);

/** Take an additional reference on @p block (balanced by one
 *  sample_block_release). Lets a consumer keep a block alive past the
 *  reader's next() call, e.g. while a worker thread still reads it. */
void sample_block_retain(sample_block_t *block);

int sample_dispatcher_init(sample_dispatcher_t *dispatcher);
void sample_dispatcher_destroy(sample_dispatcher_t *dispatcher);

/** Heap-allocate and init a dispatcher into @p out. Returns 0 / -1. */
int  sample_dispatcher_create(sample_dispatcher_t **out);
/** Destroy and free a dispatcher made by sample_dispatcher_create(), then
 *  NULL the caller's pointer. NULL-safe. */
void sample_dispatcher_free(sample_dispatcher_t **dispatcher);
void sample_dispatcher_note_drop(sample_dispatcher_t *dispatcher, int debug_enabled);
sample_block_t *sample_dispatcher_acquire_block(sample_dispatcher_t *dispatcher);
unsigned int sample_dispatcher_push_block(sample_dispatcher_t *dispatcher,
                                           sample_block_t *block);

/**
 * 1 when every reader's queue currently has room for another block, 0 when
 * any reader is full (a push now would drop for that reader) or @p
 * dispatcher is NULL. Sole-producer sources (file replay) use this to apply
 * backpressure instead of outrunning consumers; with a single producer,
 * check-then-push is race-free because only our own push can fill a queue
 * observed non-full.
 */
int sample_dispatcher_can_push(sample_dispatcher_t *dispatcher);

/**
 * Blocking acquire for backpressure paths (exhaustive replay): waits until a
 * pool block is free or @p shutdown is set. Returns the block (with one ref
 * held, as acquire_block) or NULL on shutdown (also NULL on bad arguments).
 * Poll-based so the lock-free fast path is untouched.
 */
sample_block_t *sample_dispatcher_acquire_blocking(
    sample_dispatcher_t *dispatcher,
    const _Atomic unsigned int *shutdown);

/**
 * Blocking push for backpressure paths: waits until every reader's queue has
 * room (or @p shutdown is set), then delivers to all readers. Returns the
 * number of readers delivered to, or 0 on shutdown/bad arguments. With a
 * single producer the wait-then-push is race-free.
 */
unsigned int sample_dispatcher_push_blocking(
    sample_dispatcher_t *dispatcher,
    sample_block_t *block,
    const _Atomic unsigned int *shutdown);

/**
 * 1 when every pool block is unreferenced (and therefore no reader queue can
 * hold a block either), 0 otherwise. Used to detect pipeline quiescence at
 * end of exhaustive replay.
 */
int sample_dispatcher_all_free(const sample_dispatcher_t *dispatcher);

/**
 * Total dropped blocks across this dispatcher: blocks the pool could not
 * acquire plus blocks every reader's queue rejected because it was full.
 * Both are real drops the capture loop could not keep up with.
 */
unsigned long sample_dispatcher_total_dropped(const sample_dispatcher_t *dispatcher);

int sample_reader_init(sample_reader_t *reader,
                       sample_dispatcher_t *dispatcher);
void sample_reader_destroy(sample_reader_t *reader);
void sample_reader_signal(sample_reader_t *reader);
int sample_reader_wait_pop(sample_reader_t *reader,
                            const _Atomic unsigned int *shutdown_requested,
                            sample_block_t **block);

/**
 * Describe an already-registered reader as one channel of channel-major
 * blocks (plain scalars, so no service types cross into the radio layer).
 * Copies the view fields; stride > 1 also allocates
 * view_scratch = BLOCK_CAP/M/stride + 16.
 * Fails (-1, reader left raw) on bad args (NULL, M==0, stride==0,
 * bin>=M, decimation==0, rate==0) or double-configure.
 */
int sample_reader_configure_view(sample_reader_t *reader,
                                 unsigned int bin, unsigned int M,
                                 unsigned int stride,
                                 unsigned int decimation,
                                 unsigned int rate_hz,
                                 uint32_t center_hz,
                                 float rssi_cal_db);

/**
 * The single stream function every dispatcher consumer calls. Releases the
 * previously held block, wait_pops the next one and holds it (nonzero
 * return on shutdown/bad args; any held block is kept for destroy).
 *
 * Raw mode and stride-1 views return pointers into the pool block (zero
 * copy); stride > 1 gathers into the reader-owned scratch. Empty blocks are
 * returned as-is (count 0, caller continues). Output is valid until
 * sample_reader_release_held(), the next call or destroy; single-thread
 * owner only.
 */
int sample_reader_next(sample_reader_t *reader,
                       const _Atomic unsigned int *shutdown,
                       const float complex **out_samples,
                       unsigned int *out_count,
                       uint64_t *out_base_radio);

/**
 * Release the block the last sample_reader_next() checked out (its samples
 * become invalid). Optional: next() also does this. A thread that serves
 * several readers must call it once done with each block, or every reader
 * keeps its last block pinned until its next turn.
 */
void sample_reader_release_held(sample_reader_t *reader);

/**
 * Row of bin (view_bin + @p offset) mod view_M in the block the last
 * sample_reader_next() returned, for stride-1 channel views (a neighbour
 * channel of the same block, zero copy). Its length is the count next()
 * returned. NULL without a held block or for other views.
 */
const float complex *sample_reader_view_row(const sample_reader_t *reader,
                                            int offset);

#endif
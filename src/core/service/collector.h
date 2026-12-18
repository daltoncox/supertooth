#ifndef COLLECTOR_H
#define COLLECTOR_H

#include <stddef.h>
#include <stdint.h>
#include <stdatomic.h>
#include <pthread.h>

/**
 * @file collector.h
 * @brief Bounded multi-producer / single-consumer event queue.
 *
 * Channel-processor workers (many producers) copy a decoded event into the
 * queue and return immediately, so the heavy tracking + presentation work is
 * performed by exactly one consumer thread per protocol. This decouples the
 * per-channel workers from the shared block pool (they release their sample
 * block right after submitting) and removes cross-protocol contention on the
 * tracker, which previously collapsed N parallel workers onto a single mutex.
 *
 * The queue is bounded and uses an overwrite-oldest policy on overflow so the
 * newest events (the ones the tracker prefers) survive; a `dropped` counter
 * records how many oldest entries were discarded.
 *
 * Ordered mode (exhaustive replay, see collector_set_ordered()) makes the
 * consumer's event order independent of thread scheduling: each producer
 * (source) tags its events with the block it was processing (epoch, the
 * block's first RF sample index) and reports each finished block with
 * collector_source_done(). An event is handed out only once every source has
 * finished its epoch, in (epoch, key, source, submit order) order, so the
 * consumer sees the same sequence on every run.
 */
typedef struct {
    uint64_t epoch;
    uint64_t key;
    uint64_t seq;
    uint32_t source;
    uint32_t slot;
} collector_staged_t;

typedef struct {
    pthread_mutex_t mutex;
    pthread_cond_t  cond;
    size_t item_size;
    size_t capacity;
    unsigned char *buf;   /* capacity * item_size ring buffer */
    size_t head;          /* index of next write */
    size_t tail;          /* index of oldest live item */
    size_t count;
    const _Atomic unsigned int *shutdown;
    unsigned long dropped;
    /* Exhaustive replay: submit blocks while full instead of overwriting the
     * oldest entry. Set via collector_set_blocking(); 0 preserves the
     * overwrite-oldest live behavior. */
    int blocking;

    /* Ordered mode (0 sources = off). Staged events wait in a min-heap of
     * (epoch, key, source, seq) until every source's done mark passes their
     * epoch; payloads live in a slab addressed by slot. Unbounded: the
     * sample pipeline upstream already bounds how far sources can drift. */
    size_t sources;
    uint64_t *done;              /* per source: epochs < done[s] are finished */
    collector_staged_t *heap;
    size_t heap_n, heap_cap;
    unsigned char *slab;         /* heap_cap * item_size payloads */
    uint32_t *free_slots;        /* stack of unused slab slots */
    size_t free_n;
    uint64_t next_seq;
} collector_t;

int  collector_init(collector_t *c, size_t item_size, size_t capacity,
                   const _Atomic unsigned int *shutdown);
void collector_destroy(collector_t *c);

/* Multi-producer. Copies @p item (item_size bytes) into the ring. On overflow
 * the oldest entry is discarded (overwrite-oldest) and dropped is incremented.
 * In blocking mode (see collector_set_blocking) a full queue instead waits
 * for room, escaping on shutdown; returns -1 then. Returns 0 on success, -1
 * on bad arguments. */
int  collector_submit(collector_t *c, const void *item);

/* Select blocking submit for exhaustive replay (see above). Safe to call any
 * time; the submit path reads it under the queue mutex. */
void collector_set_blocking(collector_t *c, int blocking);

/* Ordered mode for exhaustive replay (see the file comment): @p sources
 * producers, identified 0..sources-1. Call before any producer starts; 0
 * turns it off. Returns 0, or -1 on allocation failure (mode unchanged). */
int  collector_set_ordered(collector_t *c, size_t sources);

/* Submit @p item from @p source while it processes the block whose first RF
 * sample index is @p epoch; @p key (the event's RF sample index) orders
 * events within a block. Without ordered mode this is collector_submit(). */
int  collector_submit_ordered(collector_t *c, const void *item, size_t source,
                              uint64_t epoch, uint64_t key);

/* @p source has finished the block at @p epoch: its events up to that block
 * may be released once every other source is done with it too. No-op
 * without ordered mode. */
void collector_source_done(collector_t *c, size_t source, uint64_t epoch);

/* Live entry count, staged ordered events included (for quiescence
 * checks). */
size_t collector_count(const collector_t *c);

/* Entries discarded by overwrite-oldest since init (always 0 in blocking
 * mode until shutdown races it). */
unsigned long collector_dropped(const collector_t *c);

/* Single-consumer. Blocks until an item is available or @p shutdown is set.
 * Returns 0 and fills @p out_item on success, -1 when shutdown is requested and
 * the queue is empty (caller should exit its loop). In ordered mode, a
 * shutdown releases the staged events still waiting, in order, first. */
int  collector_pop(collector_t *c, void *out_item);

/* Wake a consumer blocked in collector_pop (e.g. on shutdown). */
void collector_wake(collector_t *c);

#endif /* COLLECTOR_H */

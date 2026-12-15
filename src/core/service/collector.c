/**
 * @file service/collector.c
 * @brief See collector.h.
 */

#include "collector.h"
#include "flag_util.h"
#include "time_util.h"

/* Exhaustive-mode wait for room in a full queue, re-checking shutdown. */
#define COLLECTOR_FULL_WAIT_NS 50000000L

#include <stdlib.h>
#include <string.h>
#include <stdatomic.h>
#include <time.h>

int collector_init(collector_t *c, size_t item_size, size_t capacity,
                   const _Atomic unsigned int *shutdown)
{
    if (!c || item_size == 0u || capacity == 0u || !shutdown)
        return -1;
    memset(c, 0, sizeof(*c));

    c->buf = (unsigned char *)malloc(item_size * capacity);
    if (!c->buf)
        return -1;

    if (pthread_mutex_init(&c->mutex, NULL) != 0)
    {
        free(c->buf);
        c->buf = NULL;
        return -1;
    }
    if (pthread_cond_init(&c->cond, NULL) != 0)
    {
        pthread_mutex_destroy(&c->mutex);
        free(c->buf);
        c->buf = NULL;
        return -1;
    }

    c->item_size = item_size;
    c->capacity  = capacity;
    c->shutdown  = shutdown;
    c->head = 0u;
    c->tail = 0u;
    c->count = 0u;
    c->dropped = 0u;
    c->blocking = 0;
    return 0;
}

static void collector_free_ordered(collector_t *c)
{
    free(c->done);
    free(c->heap);
    free(c->slab);
    free(c->free_slots);
    c->done = NULL;
    c->heap = NULL;
    c->slab = NULL;
    c->free_slots = NULL;
    c->sources = 0u;
    c->heap_n = c->heap_cap = c->free_n = 0u;
}

void collector_destroy(collector_t *c)
{
    if (!c)
        return;
    pthread_mutex_destroy(&c->mutex);
    pthread_cond_destroy(&c->cond);
    free(c->buf);
    c->buf = NULL;
    collector_free_ordered(c);
}

/* ---- Ordered mode ------------------------------------------------------ */

static int staged_less(const collector_staged_t *a, const collector_staged_t *b)
{
    if (a->epoch != b->epoch)
        return a->epoch < b->epoch;
    if (a->key != b->key)
        return a->key < b->key;
    if (a->source != b->source)
        return a->source < b->source;
    return a->seq < b->seq;
}

static void heap_sift_up(collector_staged_t *h, size_t i)
{
    while (i > 0u)
    {
        size_t parent = (i - 1u) / 2u;
        if (!staged_less(&h[i], &h[parent]))
            break;
        collector_staged_t t = h[i];
        h[i] = h[parent];
        h[parent] = t;
        i = parent;
    }
}

static void heap_sift_down(collector_staged_t *h, size_t n, size_t i)
{
    for (;;)
    {
        size_t l = 2u * i + 1u, r = l + 1u, m = i;
        if (l < n && staged_less(&h[l], &h[m]))
            m = l;
        if (r < n && staged_less(&h[r], &h[m]))
            m = r;
        if (m == i)
            break;
        collector_staged_t t = h[i];
        h[i] = h[m];
        h[m] = t;
        i = m;
    }
}

/* Smallest done mark: events of epochs below it are complete everywhere. */
static uint64_t ordered_min_done(const collector_t *c)
{
    uint64_t m = UINT64_MAX;
    for (size_t s = 0u; s < c->sources; s++)
        if (c->done[s] < m)
            m = c->done[s];
    return m;
}

/* Grow heap, slab and free-slot stack together (caller holds the mutex). */
static int ordered_grow(collector_t *c)
{
    size_t cap = c->heap_cap ? c->heap_cap * 2u : 256u;
    collector_staged_t *heap = realloc(c->heap, cap * sizeof(*heap));
    if (!heap)
        return -1;
    c->heap = heap;
    unsigned char *slab = realloc(c->slab, cap * c->item_size);
    if (!slab)
        return -1;
    c->slab = slab;
    uint32_t *slots = realloc(c->free_slots, cap * sizeof(*slots));
    if (!slots)
        return -1;
    c->free_slots = slots;
    /* Only new slots are free: the old ones are all in use when full. */
    for (size_t i = cap; i > c->heap_cap; i--)
        c->free_slots[c->free_n++] = (uint32_t)(i - 1u);
    c->heap_cap = cap;
    return 0;
}

int collector_set_ordered(collector_t *c, size_t sources)
{
    if (!c)
        return -1;
    uint64_t *done = NULL;
    if (sources > 0u)
    {
        done = (uint64_t *)calloc(sources, sizeof(*done));
        if (!done)
            return -1;
    }
    pthread_mutex_lock(&c->mutex);
    collector_free_ordered(c);
    c->done = done;
    c->sources = sources;
    c->next_seq = 0u;
    pthread_mutex_unlock(&c->mutex);
    return 0;
}

int collector_submit_ordered(collector_t *c, const void *item, size_t source,
                             uint64_t epoch, uint64_t key)
{
    if (!c || !item)
        return -1;
    pthread_mutex_lock(&c->mutex);
    if (c->sources == 0u || source >= c->sources)
    {
        pthread_mutex_unlock(&c->mutex);
        return collector_submit(c, item);
    }
    if (c->free_n == 0u && ordered_grow(c) != 0)
    {
        c->dropped++;
        pthread_mutex_unlock(&c->mutex);
        return -1;
    }
    uint32_t slot = c->free_slots[--c->free_n];
    memcpy(c->slab + (size_t)slot * c->item_size, item, c->item_size);
    collector_staged_t *e = &c->heap[c->heap_n];
    e->epoch = epoch;
    e->key = key;
    e->seq = c->next_seq++;
    e->source = (uint32_t)source;
    e->slot = slot;
    heap_sift_up(c->heap, c->heap_n++);
    /* Never releasable yet: this source has not finished @p epoch. */
    pthread_mutex_unlock(&c->mutex);
    return 0;
}

void collector_source_done(collector_t *c, size_t source, uint64_t epoch)
{
    if (!c)
        return;
    pthread_mutex_lock(&c->mutex);
    if (source < c->sources && epoch + 1u > c->done[source])
    {
        c->done[source] = epoch + 1u;
        if (c->heap_n > 0u && c->heap[0].epoch < ordered_min_done(c))
            pthread_cond_signal(&c->cond);
    }
    pthread_mutex_unlock(&c->mutex);
}

/* Pop the heap's head into @p out (caller holds the mutex, heap non-empty). */
static void ordered_pop_head(collector_t *c, void *out)
{
    uint32_t slot = c->heap[0].slot;
    memcpy(out, c->slab + (size_t)slot * c->item_size, c->item_size);
    c->free_slots[c->free_n++] = slot;
    c->heap[0] = c->heap[--c->heap_n];
    heap_sift_down(c->heap, c->heap_n, 0u);
}

int collector_submit(collector_t *c, const void *item)
{
    if (!c || !item)
        return -1;

    pthread_mutex_lock(&c->mutex);
    if (c->blocking)
    {
        /* Exhaustive replay: wait for room instead of discarding. Timed wait
         * so shutdown is honored even if the consumer stalls. */
        while (c->count == c->capacity)
        {
            struct timespec deadline = deadline_after_ns(COLLECTOR_FULL_WAIT_NS);
            pthread_cond_timedwait(&c->cond, &c->mutex, &deadline);
            if (flag_is_set(c->shutdown))
            {
                pthread_mutex_unlock(&c->mutex);
                return -1;
            }
        }
    }
    else if (c->count == c->capacity)
    {
        /* Overwrite-oldest: drop the tail entry to make room. */
        c->tail = (c->tail + 1u) % c->capacity;
        c->count--;
        c->dropped++;
    }
    memcpy(c->buf + c->head * c->item_size, item, c->item_size);
    c->head = (c->head + 1u) % c->capacity;
    c->count++;
    pthread_cond_signal(&c->cond);
    pthread_mutex_unlock(&c->mutex);
    return 0;
}

int collector_pop(collector_t *c, void *out_item)
{
    if (!c || !out_item)
        return -1;

    pthread_mutex_lock(&c->mutex);
    while (c->count == 0u)
    {
        if (c->heap_n > 0u &&
            (c->heap[0].epoch < ordered_min_done(c) || flag_is_set(c->shutdown)))
        {
            ordered_pop_head(c, out_item);
            pthread_mutex_unlock(&c->mutex);
            return 0;
        }
        if (flag_is_set(c->shutdown))
        {
            pthread_mutex_unlock(&c->mutex);
            return -1;
        }
        pthread_cond_wait(&c->cond, &c->mutex);
    }
    memcpy(out_item, c->buf + c->tail * c->item_size, c->item_size);
    c->tail = (c->tail + 1u) % c->capacity;
    c->count--;
    /* Wake any producer blocked in a blocking submit, plus the usual
     * consumer signalers. */
    pthread_cond_broadcast(&c->cond);
    pthread_mutex_unlock(&c->mutex);
    return 0;
}

void collector_wake(collector_t *c)
{
    if (!c)
        return;
    pthread_mutex_lock(&c->mutex);
    pthread_cond_broadcast(&c->cond);
    pthread_mutex_unlock(&c->mutex);
}

void collector_set_blocking(collector_t *c, int blocking)
{
    if (!c)
        return;
    pthread_mutex_lock(&c->mutex);
    c->blocking = blocking ? 1 : 0;
    pthread_cond_broadcast(&c->cond);
    pthread_mutex_unlock(&c->mutex);
}

size_t collector_count(const collector_t *c)
{
    collector_t *m = (collector_t *)c;
    size_t n = 0u;
    if (!m)
        return 0u;
    pthread_mutex_lock(&m->mutex);
    n = m->count + m->heap_n;
    pthread_mutex_unlock(&m->mutex);
    return n;
}

unsigned long collector_dropped(const collector_t *c)
{
    collector_t *m = (collector_t *)c;
    unsigned long n = 0ul;
    if (!m)
        return 0ul;
    pthread_mutex_lock(&m->mutex);
    n = m->dropped;
    pthread_mutex_unlock(&m->mutex);
    return n;
}

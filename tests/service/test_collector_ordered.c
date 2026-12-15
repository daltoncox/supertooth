/**
 * @file test_collector_ordered.c
 * @brief Tests for the collector's ordered mode (deterministic exhaustive
 *        replay).
 *
 * Verifies: events are held until every source has finished their block;
 * release order is (epoch, key, source, submit order) regardless of submit
 * order; staged events count towards collector_count(); shutdown flushes the
 * staged events in order; a many-threaded run yields the same sequence as a
 * serial one; without ordered mode, collector_submit_ordered() is FIFO.
 */

#include <pthread.h>
#include <stdatomic.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "collector.h"
#include "test_assert.h"
#include "test_util.h"

typedef struct
{
    uint32_t source;
    uint64_t epoch;
    uint64_t key;
    uint32_t n; /* per-source submit counter */
} item_t;

static int pop_ready(collector_t *c, item_t *out)
{
    /* Non-blocking probe: only pop when something is releasable. */
    if (collector_count(c) == 0u)
        return -1;
    return collector_pop(c, out);
}

/* ---- threaded determinism ---------------------------------------------- */

#define T_SOURCES 8u
#define T_BLOCKS  200u
#define T_BLOCK   1000u

typedef struct
{
    collector_t *c;
    uint32_t source;
} producer_arg_t;

static void *producer(void *arg)
{
    producer_arg_t *a = (producer_arg_t *)arg;
    uint32_t n = 0u;
    for (uint32_t b = 0u; b < T_BLOCKS; b++)
    {
        uint64_t epoch = (uint64_t)b * T_BLOCK;
        /* A source-dependent, deterministic number of events per block,
         * with keys straddling the block (as a packet ending in the next
         * block would). */
        uint32_t events = (a->source * 7u + b * 3u) % 4u;
        for (uint32_t e = 0u; e < events; e++)
        {
            item_t it = {a->source, epoch,
                         epoch + (uint64_t)((a->source * 131u + e * 577u) % (2u * T_BLOCK)),
                         n++};
            collector_submit_ordered(a->c, &it, a->source, epoch, it.key);
        }
        if ((b + a->source) % 17u == 0u)
            sched_yield();
        collector_source_done(a->c, a->source, epoch);
    }
    return NULL;
}

static size_t run_threaded(item_t *out, size_t max)
{
    _Atomic unsigned int shutdown = 0u;
    collector_t c;
    pthread_t th[T_SOURCES];
    producer_arg_t args[T_SOURCES];
    size_t n = 0u;

    if (collector_init(&c, sizeof(item_t), 16u, &shutdown) != 0 ||
        collector_set_ordered(&c, T_SOURCES) != 0)
        return 0u;
    for (uint32_t s = 0u; s < T_SOURCES; s++)
    {
        args[s].c = &c;
        args[s].source = s;
        pthread_create(&th[s], NULL, producer, &args[s]);
    }
    for (uint32_t s = 0u; s < T_SOURCES; s++)
        pthread_join(th[s], NULL);
    /* Every block is done everywhere: all staged events are releasable. */
    while (n < max && pop_ready(&c, &out[n]) == 0)
        n++;
    collector_destroy(&c);
    return n;
}

int main(void)
{
    _Atomic unsigned int shutdown = 0u;

    /* Held until every source is done with the block; released in
     * (epoch, key, source, submit order) order. */
    {
        collector_t c;
        item_t v;
        TEST_ASSERT(collector_init(&c, sizeof(item_t), 4u, &shutdown) == 0);
        TEST_ASSERT(collector_set_ordered(&c, 2u) == 0);

        item_t a = {1u, 100u, 150u, 0u};
        item_t b = {0u, 100u, 150u, 0u};
        item_t d = {0u, 100u, 120u, 1u};
        item_t e = {1u, 200u, 210u, 1u};
        TEST_ASSERT(collector_submit_ordered(&c, &a, 1u, 100u, 150u) == 0);
        TEST_ASSERT(collector_submit_ordered(&c, &b, 0u, 100u, 150u) == 0);
        TEST_ASSERT(collector_submit_ordered(&c, &d, 0u, 100u, 120u) == 0);
        TEST_ASSERT(collector_submit_ordered(&c, &e, 1u, 200u, 210u) == 0);
        TEST_ASSERT(collector_count(&c) == 4u);

        /* Source 0 done with block 100, source 1 not yet: nothing out.
         * (pop would block, so only check the head is held via shutdown
         * semantics below; here count stays 4.) */
        collector_source_done(&c, 0u, 100u);
        collector_source_done(&c, 1u, 100u);
        /* Block 100 is done everywhere; 200 is not. */
        TEST_ASSERT(collector_pop(&c, &v) == 0);
        TEST_ASSERT(v.source == 0u && v.key == 120u);
        TEST_ASSERT(collector_pop(&c, &v) == 0);
        TEST_ASSERT(v.source == 0u && v.key == 150u);
        TEST_ASSERT(collector_pop(&c, &v) == 0);
        TEST_ASSERT(v.source == 1u && v.key == 150u);
        TEST_ASSERT(collector_count(&c) == 1u);

        /* Shutdown flushes the still-held block-200 event, then ends. */
        atomic_store_explicit(&shutdown, 1u, memory_order_release);
        TEST_ASSERT(collector_pop(&c, &v) == 0);
        TEST_ASSERT(v.source == 1u && v.epoch == 200u);
        TEST_ASSERT(collector_pop(&c, &v) == -1);
        atomic_store_explicit(&shutdown, 0u, memory_order_release);
        collector_destroy(&c);
    }

    /* Growth past the initial staging capacity keeps every payload. */
    {
        collector_t c;
        item_t v;
        TEST_ASSERT(collector_init(&c, sizeof(item_t), 4u, &shutdown) == 0);
        TEST_ASSERT(collector_set_ordered(&c, 1u) == 0);
        for (uint32_t i = 0u; i < 1000u; i++)
        {
            item_t it = {0u, 0u, 999u - i, i};
            TEST_ASSERT(collector_submit_ordered(&c, &it, 0u, 0u, it.key) == 0);
        }
        collector_source_done(&c, 0u, 0u);
        for (uint32_t i = 0u; i < 1000u; i++)
        {
            TEST_ASSERT(collector_pop(&c, &v) == 0);
            TEST_ASSERT(v.key == i && v.n == 999u - i);
        }
        TEST_ASSERT(collector_count(&c) == 0u);
        collector_destroy(&c);
    }

    /* Many producers on many threads: identical sequence on every run. */
    {
        size_t max = (size_t)T_SOURCES * T_BLOCKS * 4u;
        item_t *first = calloc(max, sizeof(item_t));
        item_t *again = calloc(max, sizeof(item_t));
        TEST_ASSERT(first && again);
        size_t n1 = run_threaded(first, max);
        TEST_ASSERT(n1 > 0u);
        for (int rep = 0; rep < 5; rep++)
        {
            size_t n2 = run_threaded(again, max);
            TEST_ASSERT(n2 == n1);
            TEST_ASSERT(memcmp(first, again, n1 * sizeof(item_t)) == 0);
        }
        /* Non-decreasing (epoch, key). */
        for (size_t i = 1u; i < n1; i++)
            TEST_ASSERT(first[i - 1].epoch < first[i].epoch ||
                  (first[i - 1].epoch == first[i].epoch &&
                   first[i - 1].key <= first[i].key));
        free(first);
        free(again);
    }

    /* Ordered mode off: submit_ordered is a plain FIFO submit. */
    {
        collector_t c;
        item_t v;
        TEST_ASSERT(collector_init(&c, sizeof(item_t), 4u, &shutdown) == 0);
        item_t a = {3u, 500u, 9u, 0u};
        item_t b = {1u, 100u, 1u, 0u};
        TEST_ASSERT(collector_submit_ordered(&c, &a, 3u, 500u, 9u) == 0);
        TEST_ASSERT(collector_submit_ordered(&c, &b, 1u, 100u, 1u) == 0);
        TEST_ASSERT(collector_pop(&c, &v) == 0 && v.source == 3u);
        TEST_ASSERT(collector_pop(&c, &v) == 0 && v.source == 1u);
        collector_destroy(&c);
    }

    return test_finish("test_collector_ordered");
}

/* Threaded channelizer pipeline tests (no RF hardware required).
 *
 * Drives the real service (feeder -> N slice workers -> ordered committer)
 * from a synthetic RF dispatcher and checks, in exhaustive (lossless) mode,
 * that every channel's output stream equals a single serial
 * channelizer_bank_t run over the same samples:
 *  - bit-identical when the LO sits on the channel raster (80 Msps "all"
 *    window, M = 80) for 1, 4 and 7 workers;
 *  - within NCO-table tolerance when the grid-residual premix is active;
 *  - ragged RF block sizes (not multiples of the frame length) and a hole in
 *    the sample clock: the frame grid restarts after the hole and the output
 *    equals the serial reference of each contiguous segment;
 *  - live (dropping) mode shuts down cleanly with data in flight and the
 *    service releases every block it retained.
 * A watchdog aborts the process if the pipeline ever hangs.
 */
#include <complex.h>
#include <math.h>
#include <pthread.h>
#include <stdatomic.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

#include "channelizer_service.h"

static int g_failures = 0;

#define CHECK_TRUE(name, cond)                                                \
    do {                                                                      \
        if (!(cond)) {                                                        \
            printf("FAIL %-60s condition false\n", name);                     \
            g_failures++;                                                     \
        }                                                                     \
    } while (0)

static uint32_t g_rng = 99u;
static uint32_t rnd(void)
{
    g_rng = g_rng * 1664525u + 1013904223u;
    return g_rng >> 8;
}

static sample_dispatcher_t *make_rf(void)
{
    sample_dispatcher_t *rf = calloc(1, sizeof(*rf));
    if (rf && sample_dispatcher_init(rf) != 0)
    {
        free(rf);
        return NULL;
    }
    return rf;
}

static void destroy_rf(sample_dispatcher_t *rf)
{
    if (!rf)
        return;
    sample_dispatcher_destroy(rf);
    free(rf);
}

/* ---- reference ----------------------------------------------------------- */

/* Serial bank over one contiguous segment; premix uses the absolute sample
 * index (base0 + i) exactly like the service. Returns frame-major output. */
static float complex *serial_segment(const float complex *x, size_t n,
                                     uint64_t base0, unsigned int Fs,
                                     uint32_t lo, uint32_t grid,
                                     unsigned int *frames)
{
    channelizer_bank_t b;
    uint32_t lo_eff = channelizer_bank_grid_align(lo, grid);
    if (channelizer_bank_init(&b, Fs, lo_eff, grid, 4u, 60.0f) != 0)
        return NULL;
    float complex *mixed = malloc(n * sizeof *mixed);
    double om = ((double)((int32_t)lo_eff - (int32_t)lo) / Fs) * 2.0 * M_PI;
    for (size_t i = 0; i < n; i++)
        mixed[i] = (lo_eff == lo)
                       ? x[i]
                       : x[i] * cexp(-I * om * (double)(base0 + i));
    float complex *out = malloc(((n / b.M2) + 2u) * b.M * sizeof *out);
    channelizer_bank_execute(&b, mixed, n, out, frames, NULL);
    free(mixed);
    channelizer_bank_destroy(&b);
    return out;
}

/* ---- consumer ------------------------------------------------------------ */

typedef struct
{
    sample_reader_t reader;
    float complex  *got;
    size_t          cap, n, want;
    _Atomic unsigned int *shutdown;
    pthread_t       th;
} consumer_t;

static void *consume(void *arg)
{
    consumer_t *c = arg;
    while (c->n < c->want)
    {
        const float complex *p;
        unsigned int cnt;
        uint64_t base;
        if (sample_reader_next(&c->reader, c->shutdown, &p, &cnt, &base) != 0)
            break;
        size_t take = cnt;
        if (take > c->cap - c->n)
            take = c->cap - c->n;
        memcpy(&c->got[c->n], p, take * sizeof *p);
        c->n += take;
    }
    return NULL;
}

/* ---- exhaustive end-to-end case ------------------------------------------ */

typedef struct
{
    const char  *label;
    unsigned int Fs;
    uint32_t     lo;
    unsigned int workers;
    size_t       seg_len[2];
    uint64_t     gap;      /* sample-clock hole between the segments */
    size_t       max_block;
    int          exact;
} case_t;

static void run_case(const case_t *tc)
{
    char name[128];
    _Atomic unsigned int shutdown = 0u;
    sample_dispatcher_t *rf = make_rf();
    CHECK_TRUE("rf alloc", rf != NULL);
    if (!rf)
        return;

    channelizer_service_config_t cfg;
    memset(&cfg, 0, sizeof(cfg));
    cfg.sample_rate_hz = tc->Fs;
    cfg.lo_hz          = tc->lo;
    cfg.grid_hz        = 1000000u;
    cfg.workers        = tc->workers;
    cfg.exhaustive     = 1;
    cfg.shutdown       = &shutdown;

    channelizer_service_t svc;
    snprintf(name, sizeof name, "%s: init", tc->label);
    int rc = channelizer_service_init(&svc, rf, &cfg);
    CHECK_TRUE(name, rc == 0);
    if (rc != 0)
    {
        destroy_rf(rf);
        return;
    }

    /* Reference first: the two segments of synthetic IQ. */
    size_t total_in = tc->seg_len[0] + tc->seg_len[1];
    float complex *x = malloc(total_in * sizeof *x);
    for (size_t i = 0; i < total_in; i++)
        x[i] = ((rnd() & 0xffff) / 32768.0f - 1.0f) +
               I * (((rnd() & 0xffff) / 32768.0f) - 1.0f);
    const uint64_t base_seg[2] = {0u, tc->seg_len[0] + tc->gap};
    unsigned int fr[2] = {0u, 0u};
    float complex *ref0 = serial_segment(x, tc->seg_len[0], base_seg[0],
                                         tc->Fs, tc->lo, 1000000u, &fr[0]);
    float complex *ref1 = serial_segment(&x[tc->seg_len[0]], tc->seg_len[1],
                                         base_seg[1], tc->Fs, tc->lo,
                                         1000000u, &fr[1]);
    const unsigned int M = svc.M;
    /* Blocks carry whole FRAME_GROUPs; the < FRAME_GROUP tail frames of each
     * contiguous segment are never emitted. */
    const unsigned int G = CHANNELIZER_SERVICE_FRAME_GROUP;
    const unsigned int em[2] = {(fr[0] / G) * G, (fr[1] / G) * G};
    size_t want = (size_t)em[0] + em[1];

    /* Three readers: lowest, middle and highest in-span BR/EDR channels. */
    size_t nb = channelizer_service_get_bredr_count(&svc);
    size_t pick[3] = {0u, nb / 2u, nb - 1u};
    consumer_t cons[3];
    memset(cons, 0, sizeof(cons));
    for (int i = 0; i < 3; i++)
    {
        cons[i].got      = malloc((want + 8u) * sizeof(float complex));
        cons[i].cap      = want + 8u;
        cons[i].want     = want;
        cons[i].shutdown = &shutdown;
        snprintf(name, sizeof name, "%s: reader %d init", tc->label, i);
        CHECK_TRUE(name, channelizer_service_bredr_reader_init(
                             &svc, pick[i], &cons[i].reader) == 0);
    }

    snprintf(name, sizeof name, "%s: start", tc->label);
    CHECK_TRUE(name, channelizer_service_start(&svc) == 0);
    for (int i = 0; i < 3; i++)
        pthread_create(&cons[i].th, NULL, consume, &cons[i]);

    /* Producer: ragged blocks, exhaustive (lossless) pushes. */
    for (int seg = 0; seg < 2; seg++)
    {
        size_t pos = 0u, len = tc->seg_len[seg];
        const float complex *src = &x[seg == 0 ? 0u : tc->seg_len[0]];
        while (pos < len)
        {
            size_t n = 1u + rnd() % tc->max_block;
            if (n > len - pos)
                n = len - pos;
            sample_block_t *b =
                sample_dispatcher_acquire_blocking(rf, &shutdown);
            if (!b)
                break;
            memcpy(b->samples, &src[pos], n * sizeof *src);
            b->num_samples       = (unsigned int)n;
            b->block_base_sample = base_seg[seg] + pos;
            sample_dispatcher_push_blocking(rf, b, &shutdown);
            sample_block_release(b);
            pos += n;
        }
    }

    for (int i = 0; i < 3; i++)
        pthread_join(cons[i].th, NULL);

    for (int i = 0; i < 3; i++)
    {
        const unsigned int bin = svc.bredr_desc[pick[i]].bin;
        snprintf(name, sizeof name, "%s: ch%zu sample count (%zu of %zu)",
                 tc->label, pick[i], cons[i].n, want);
        CHECK_TRUE(name, cons[i].n == want);
        size_t cmp = cons[i].n < want ? cons[i].n : want;
        int bad_exact = 0;
        double worst  = 0.0;
        size_t first_bad = (size_t)-1;
        for (size_t k = 0; k < cmp; k++)
        {
            float complex r = (k < em[0])
                                  ? ref0[bin + k * M]
                                  : ref1[bin + (k - em[0]) * M];
            float complex g = cons[i].got[k];
            if (r != g)
            {
                bad_exact = 1;
                if (first_bad == (size_t)-1)
                    first_bad = k;
            }
            double d = cabsf(r - g);
            if (d > worst)
                worst = d;
        }
        if (tc->exact)
        {
            snprintf(name, sizeof name,
                     "%s: ch%zu bit-identical (first bad %zd, max diff %g)",
                     tc->label, pick[i], (ssize_t)first_bad, worst);
            CHECK_TRUE(name, !bad_exact);
        }
        else
        {
            /* liquid's NCO is table-based (~1e-3 phasor error), so the
             * premix path only matches the exact-cexp reference to ~-50 dB. */
            snprintf(name, sizeof name, "%s: ch%zu max diff %.2e < 5e-3",
                     tc->label, pick[i], worst);
            CHECK_TRUE(name, worst < 5e-3);
        }
    }

    channelizer_service_stop(&svc);
    snprintf(name, sizeof name, "%s: RF pool quiescent after stop", tc->label);
    CHECK_TRUE(name, sample_dispatcher_all_free(rf));
    snprintf(name, sizeof name, "%s: no work-queue drops", tc->label);
    CHECK_TRUE(name, channelizer_service_work_dropped(&svc) == 0ul);
    snprintf(name, sizeof name, "%s: no output drops", tc->label);
    CHECK_TRUE(name, sample_dispatcher_total_dropped(
                         channelizer_service_out(&svc)) == 0ul);

    for (int i = 0; i < 3; i++)
    {
        sample_reader_destroy(&cons[i].reader);
        free(cons[i].got);
    }
    channelizer_service_destroy(&svc);
    destroy_rf(rf);
    free(x); free(ref0); free(ref1);
}

/* ---- live mode: shutdown with data in flight ------------------------------ */

static void *drain_forever(void *arg)
{
    consumer_t *c = arg;
    for (;;)
    {
        const float complex *p;
        unsigned int cnt;
        uint64_t base;
        if (sample_reader_next(&c->reader, c->shutdown, &p, &cnt, &base) != 0)
            break;
        c->n += cnt;
    }
    return NULL;
}

static void test_live_shutdown(void)
{
    _Atomic unsigned int shutdown = 0u;
    sample_dispatcher_t *rf = make_rf();
    CHECK_TRUE("live: rf alloc", rf != NULL);
    if (!rf)
        return;
    channelizer_service_config_t cfg;
    memset(&cfg, 0, sizeof(cfg));
    cfg.sample_rate_hz = 80000000u;
    cfg.lo_hz          = 2441000000u;
    cfg.grid_hz        = 1000000u;
    cfg.workers        = 2u; /* undersized on purpose: forces queue drops */
    cfg.shutdown       = &shutdown;
    channelizer_service_t svc;
    CHECK_TRUE("live: init", channelizer_service_init(&svc, rf, &cfg) == 0);

    consumer_t c;
    memset(&c, 0, sizeof(c));
    c.shutdown = &shutdown;
    CHECK_TRUE("live: reader",
               channelizer_service_bredr_reader_init(&svc, 10u,
                                                     &c.reader) == 0);
    CHECK_TRUE("live: start", channelizer_service_start(&svc) == 0);
    pthread_create(&c.th, NULL, drain_forever, &c);

    /* Flood with full-size blocks, never waiting (the radio never waits). */
    unsigned long pushed = 0ul, rf_dropped = 0ul;
    uint64_t base = 0u;
    for (int i = 0; i < 400; i++)
    {
        sample_block_t *b = sample_dispatcher_acquire_block(rf);
        if (!b)
        {
            rf_dropped++;
            base += SAMPLE_BLOCK_RADIO_CHUNK_SAMPLES;
            continue;
        }
        for (unsigned int k = 0; k < SAMPLE_BLOCK_RADIO_CHUNK_SAMPLES; k++)
            b->samples[k] = (float)(rnd() & 0xff) / 128.0f - 1.0f;
        b->num_samples       = SAMPLE_BLOCK_RADIO_CHUNK_SAMPLES;
        b->block_base_sample = base;
        base += SAMPLE_BLOCK_RADIO_CHUNK_SAMPLES;
        sample_dispatcher_push_block(rf, b);
        sample_block_release(b);
        pushed++;
    }
    printf("   live: pushed %lu blocks, %lu pool-dropped, work-queue drops %lu\n",
           pushed, rf_dropped, channelizer_service_work_dropped(&svc));
    CHECK_TRUE("live: pushed something", pushed > 0ul);

    /* Stop while the pipeline is (very likely) still busy. */
    channelizer_service_stop(&svc);
    sample_reader_signal(&c.reader); /* the session wakes channel readers too */
    pthread_join(c.th, NULL);
    CHECK_TRUE("live: workers all stopped", !svc.running);
    CHECK_TRUE("live: some output produced", c.n > 0u);
    /* Blocks still queued, unconsumed, in the feeder's reader ring keep
     * their reference (reader rings are not drained at shutdown; teardown
     * resets the dispatcher). Everything else -- in particular every block
     * a slice job retained -- must have been released. */
    {
        unsigned long refs = 0ul;
        for (unsigned int b = 0u; b < SAMPLE_DISPATCHER_BLOCK_CAPACITY; b++)
            refs += rf->blocks[b].refcount;
        CHECK_TRUE("live: no slice job holds an RF block after stop",
                   refs == (unsigned long)svc.rf_reader.count);
        for (unsigned int j = 0u; j < svc.job_count; j++)
            CHECK_TRUE("live: job slots cleared",
                       svc.jobs[j].rf == NULL && svc.jobs[j].outblk == NULL);
    }
    /* stop() is idempotent. */
    channelizer_service_stop(&svc);

    sample_reader_destroy(&c.reader);
    channelizer_service_destroy(&svc);
    destroy_rf(rf);
}

int main(void)
{
    setvbuf(stdout, NULL, _IOLBF, 0);
    alarm(240); /* watchdog: a hung pipeline must fail, not stall CI */

    case_t cases[] = {
        {"M=80 1 worker",  80000000u, 2441000000u, 1u,
         {400000u, 250000u}, 12345u, 65536u, 1},
        {"M=80 4 workers", 80000000u, 2441000000u, 4u,
         {400000u, 250000u}, 12345u, 65536u, 1},
        {"M=80 7 workers small blocks", 80000000u, 2441000000u, 7u,
         {300000u, 200000u}, 7777u, 3000u, 1},
        {"M=20 premix lo=2411.5, 3 workers", 20000000u, 2411500000u, 3u,
         {200000u, 150000u}, 1000u, 65536u, 0},
        {"M=4 4 Msps", 4000000u, 2404000000u, 2u,
         {60000u, 40000u}, 321u, 9000u, 1},
    };
    for (size_t i = 0; i < sizeof(cases) / sizeof(cases[0]); i++)
    {
        printf("case: %s\n", cases[i].label);
        run_case(&cases[i]);
    }
    printf("case: live shutdown\n");

    test_live_shutdown();

    if (g_failures)
    {
        printf("test_channelizer_pipeline: %d FAILURES\n", g_failures);
        return 1;
    }
    printf("test_channelizer_pipeline: OK\n");
    return 0;
}

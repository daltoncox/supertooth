/**
 * @file service/channelizer_service.c
 * @brief See channelizer_service.h.
 */

#ifndef _GNU_SOURCE
#define _GNU_SOURCE
#endif
#include "channelizer_service.h"

#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

/* RF centres (Hz). BLE geometry mirrors ble_bitstream_decoder.h without
 * pulling the protocol headers into the service. */
#define SVC_BREDR_BASE_HZ 2402000000u
#define SVC_BREDR_STEP_HZ 1000000u
#define SVC_BLE_BASE_HZ 2402000000u
#define SVC_BLE_STEP_HZ 2000000u

/* Waiters re-check the shutdown flag at least this often even if a wakeup
 * is missed. */
#define SVC_WAIT_NS 20000000L

/* Window-width policy (UI-facing): the widths the CLI/GUI offer are the
 * historical even <=20 MHz equal splits, so the allowlist stays identical
 * even though the planner itself is no longer lane-bound. */
#define SVC_POLICY_LANE_RATE_HZ 20000000u
#define SVC_POLICY_MAX_LANES 4u

int channelizer_service_plan(unsigned int sample_rate_hz,
                              uint32_t grid_hz,
                              unsigned int *M_out)
{
    if (sample_rate_hz == 0u || grid_hz == 0u)
        return -1;
    if (grid_hz != CHANNELIZER_BANK_GRID_BR_EDR_HZ &&
        grid_hz != CHANNELIZER_BANK_GRID_BLE_HZ)
        return -1;
    if (sample_rate_hz % 1000000u != 0u ||
        sample_rate_hz > CHANNELIZER_SERVICE_MAX_RATE_HZ)
        return -1;
    if (sample_rate_hz % grid_hz != 0u)
        return -1;
    unsigned int M = sample_rate_hz / grid_hz;
    if (M < 2u || (M & 1u) != 0u)
        return -1; /* firpfbch2 requires an even bin count */
    if (M_out)
        *M_out = M;
    return 0;
}

/* Is (Fs, grid) one of the offered window widths? (See policy note above.) */
static int svc_policy_ok(unsigned int sample_rate_hz, uint32_t grid_hz)
{
    if (channelizer_service_plan(sample_rate_hz, grid_hz, NULL) != 0)
        return 0;
    unsigned int K = (sample_rate_hz + SVC_POLICY_LANE_RATE_HZ - 1u) /
                     SVC_POLICY_LANE_RATE_HZ;
    if (K < 1u || K > SVC_POLICY_MAX_LANES || sample_rate_hz % K != 0u)
        return 0;
    unsigned int lane_hz = sample_rate_hz / K;
    if (lane_hz % grid_hz != 0u)
        return 0;
    unsigned int M = lane_hz / grid_hz;
    return M >= 2u && (M & 1u) == 0u;
}

unsigned int channelizer_service_worker_count_for(unsigned int sample_rate_hz,
                                                   unsigned int requested)
{
    unsigned int n = requested;
    if (n == 0u)
    {
        n = (sample_rate_hz + CHANNELIZER_SERVICE_AUTO_WORKER_RATE_HZ - 1u) /
            CHANNELIZER_SERVICE_AUTO_WORKER_RATE_HZ;
        long cores = sysconf(_SC_NPROCESSORS_ONLN);
        if (cores >= 1 && n > (unsigned int)cores)
            n = (unsigned int)cores;
    }
    if (n < 1u)
        n = 1u;
    if (n > CHANNELIZER_SERVICE_MAX_WORKERS)
        n = CHANNELIZER_SERVICE_MAX_WORKERS;
    return n;
}

int channelizer_service_valid_bredr_count(unsigned int C)
{
    /* "all" mode: C == 79 covers the full 0..78 band but requires an 80 Msps
     * input (LO 2441 MHz, span 2401..2481 MHz), so it plans at 80 MHz rather
     * than 79 MHz. The LO lands on the 1 MHz raster, so there is no
     * half-channel grid residual to premix. */
    if (C == CHANNELIZER_SERVICE_MAX_BREDR_CHANNELS)
        return svc_policy_ok(80000000u, CHANNELIZER_BANK_GRID_BR_EDR_HZ);
    if (C < 2u || C > CHANNELIZER_SERVICE_MAX_BREDR_CHANNELS)
        return 0;
    if ((C & 1u) != 0u)
        return 0;
    return svc_policy_ok(C * 1000000u, CHANNELIZER_BANK_GRID_BR_EDR_HZ);
}

unsigned int channelizer_service_snap_bredr_count(unsigned int C)
{
    /* Snap preserves the "all" sentinel: any request >= 79 lands on 79
     * (80 Msps input) rather than flooring to the even table. */
    if (C >= CHANNELIZER_SERVICE_MAX_BREDR_CHANNELS)
    {
        if (channelizer_service_valid_bredr_count(
                CHANNELIZER_SERVICE_MAX_BREDR_CHANNELS))
            return CHANNELIZER_SERVICE_MAX_BREDR_CHANNELS;
        C = CHANNELIZER_SERVICE_MAX_BREDR_CHANNELS - 1u;
    }
    C &= ~1u;
    while (C >= 2u)
    {
        if (channelizer_service_valid_bredr_count(C))
            return C;
        C -= 2u;
    }
    return 0u;
}

int channelizer_service_valid_sample_rate(unsigned int sample_rate_hz,
                                           uint32_t grid_hz)
{
    if (svc_policy_ok(sample_rate_hz, grid_hz))
        return 1;
    /* 2 MHz -> 1 MHz fallback (BLE-only power saver). */
    if (grid_hz == CHANNELIZER_BANK_GRID_BLE_HZ &&
        svc_policy_ok(sample_rate_hz, CHANNELIZER_BANK_GRID_BR_EDR_HZ))
        return 1;
    return 0;
}

/* Max new RF samples per slice so one slice's frames (plus the up to
 * FRAME_GROUP-1 frames carried over from the previous slice) always fit one
 * output block, with margin so the emit count never needs clamping. */
static size_t svc_max_slice(unsigned int M, unsigned int M2)
{
    const size_t CAP = SAMPLE_BLOCK_SAMPLE_CAPACITY;
    size_t max_frames = CAP / (size_t)M;
    max_frames = max_frames > 12u ? max_frames - 8u : 4u;
    return max_frames * (size_t)M2;
}

static int svc_alloc_dispatcher(sample_dispatcher_t **out)
{
    *out = (sample_dispatcher_t *)calloc(1, sizeof(**out));
    if (!*out)
        return -1;
    if (sample_dispatcher_init(*out) != 0)
    {
        free(*out);
        *out = NULL;
        return -1;
    }
    return 0;
}

static void svc_free_dispatcher(sample_dispatcher_t **d)
{
    if (!d || !*d)
        return;
    sample_dispatcher_destroy(*d);
    free(*d);
    *d = NULL;
}

static void svc_build_descriptors(channelizer_service_t *s)
{
    const unsigned int Fs = s->cfg.sample_rate_hz;
    const unsigned int stride = s->grid_actual_hz / 1000000u;

    s->bredr_count = 0u;
    for (unsigned int c = 0u;
         c < CHANNELIZER_SERVICE_MAX_BREDR_CHANNELS; c++)
    {
        uint32_t center =
            SVC_BREDR_BASE_HZ + (uint64_t)c * SVC_BREDR_STEP_HZ;
        int32_t offset = (int32_t)center - (int32_t)s->cfg.lo_hz;
        if (labs((long)offset) >= (int32_t)(Fs / 2u))
            continue;
        int bin = channelizer_bank_bin_for_center(
            s->M, s->lo_eff_hz, center, s->grid_actual_hz);
        if (bin < 0)
            continue;
        channelizer_channel_t *d =
            &s->bredr_desc[s->bredr_count++];
        d->dispatcher       = s->out;
        d->bin              = (unsigned int)bin;
        d->M                = s->M;
        d->stride           = 1u; /* BR/EDR always reads every frame */
        d->input_decimation = s->M2;
        d->center_hz        = center;
        d->rssi_cal_db      = CHANNELIZER_BANK_RSSI_CAL_DB;
    }

    /* BLE descriptors use the service grid (stride 2 at 2 MHz): only the
     * BLE-only service requests 2 MHz; hybrid BLE fans out over the shared
     * 1 MHz service with stride 1. */
    s->ble_count = 0u;
    for (unsigned int rf = 0u;
         rf < CHANNELIZER_SERVICE_MAX_BLE_CHANNELS; rf++)
    {
        uint32_t center =
            SVC_BLE_BASE_HZ + (uint64_t)rf * SVC_BLE_STEP_HZ;
        int32_t offset = (int32_t)center - (int32_t)s->cfg.lo_hz;
        if (labs((long)offset) >= (int32_t)(Fs / 2u))
            continue;
        int bin = channelizer_bank_bin_for_center(
            s->M, s->lo_eff_hz, center, s->grid_actual_hz);
        if (bin < 0)
            continue;
        channelizer_channel_t *d = &s->ble_desc[s->ble_count++];
        d->dispatcher       = s->out;
        d->bin              = (unsigned int)bin;
        d->M                = s->M;
        d->stride           = stride;
        d->input_decimation = s->M2 * stride;
        d->center_hz        = center;
        d->rssi_cal_db      = CHANNELIZER_BANK_RSSI_CAL_DB;
    }
}

int channelizer_service_init(channelizer_service_t *s,
                              sample_dispatcher_t *rf,
                              const channelizer_service_config_t *cfg)
{
    if (!s || !rf || !cfg || cfg->sample_rate_hz == 0u)
        return -1;
    if (cfg->grid_hz != CHANNELIZER_BANK_GRID_BR_EDR_HZ &&
        cfg->grid_hz != CHANNELIZER_BANK_GRID_BLE_HZ)
        return -1;
    memset(s, 0, sizeof(*s));
    s->cfg = *cfg;
    s->rf  = rf;

    /* 2 MHz -> 1 MHz fallback (BLE-only power saver). */
    uint32_t grid = cfg->grid_hz;
    unsigned int M = 0u;
    if (channelizer_service_plan(cfg->sample_rate_hz, grid, &M) != 0)
    {
        if (grid != CHANNELIZER_BANK_GRID_BLE_HZ ||
            channelizer_service_plan(cfg->sample_rate_hz,
                                      CHANNELIZER_BANK_GRID_BR_EDR_HZ,
                                      &M) != 0)
            return -1;
        grid = CHANNELIZER_BANK_GRID_BR_EDR_HZ;
    }
    s->grid_actual_hz = grid;
    s->M              = M;
    s->M2             = M / 2u;
    s->lo_eff_hz      = channelizer_bank_grid_align(cfg->lo_hz, grid);
    s->workers        = channelizer_service_worker_count_for(
        cfg->sample_rate_hz, cfg->workers);
    s->max_slice      = svc_max_slice(M, s->M2);

    unsigned int m  = cfg->m != 0u ? cfg->m : CHANNELIZER_BANK_DEFAULT_M;
    float as = cfg->as != 0.0f ? cfg->as : CHANNELIZER_BANK_DEFAULT_AS;
    s->hist_frames = channelizer_slice_hist_frames(m);

    unsigned int n_dsp = 0u;
    size_t hist_cap = channelizer_slice_max_hist(s->M2, s->hist_frames,
                                                 CHANNELIZER_SERVICE_FRAME_GROUP);
    s->max_hist = hist_cap;

    s->job_count = s->workers * CHANNELIZER_SERVICE_SLICES_PER_WORKER +
                   CHANNELIZER_SERVICE_SLICES_EXTRA;

    if (pthread_mutex_init(&s->mu, NULL) != 0)
        goto fail;
    if (pthread_mutex_init(&s->out_mu, NULL) != 0)
    {
        pthread_mutex_destroy(&s->mu);
        goto fail;
    }
    if (pthread_cond_init(&s->work_cv, NULL) != 0 ||
        pthread_cond_init(&s->space_cv, NULL) != 0 ||
        pthread_cond_init(&s->commit_cv, NULL) != 0)
    {
        pthread_mutex_destroy(&s->mu);
        pthread_mutex_destroy(&s->out_mu);
        goto fail;
    }
    s->sync_live = 1;

    if (svc_alloc_dispatcher(&s->out) != 0)
        goto fail;

    for (unsigned int k = 0u; k < s->workers; k++)
    {
        if (channelizer_slice_init(&s->slice_dsp[k], cfg->sample_rate_hz,
                                   cfg->lo_hz, grid, m, as) != 0)
            goto fail;
        n_dsp++;
        s->xpose[k] = (float complex *)malloc(
            SAMPLE_BLOCK_SAMPLE_CAPACITY * sizeof(float complex));
        if (!s->xpose[k])
            goto fail;
    }
    s->dsps_live = 1;

    s->tail_cap = hist_cap;
    s->tail     = (float complex *)calloc(hist_cap, sizeof(float complex));
    if (!s->tail)
        goto fail;
    for (unsigned int j = 0u; j < s->job_count; j++)
    {
        s->jobs[j].hist =
            (float complex *)calloc(hist_cap, sizeof(float complex));
        if (!s->jobs[j].hist)
            goto fail;
        s->free_stack[s->free_n++] = s->job_count - 1u - j;
    }

    if (sample_reader_init(&s->rf_reader, rf) != 0)
        goto fail;
    s->reader_live = 1;

    svc_build_descriptors(s);
    if (s->bredr_count == 0u && s->ble_count == 0u)
        goto fail;
    if (s->cfg.debug)
    {
        fprintf(stderr,
                "[chan_svc] lo=%u eff=%u Fs=%u grid=%u M=%u M2=%u workers=%u "
                "hist=%u frames: %zu BLE + %zu BR/EDR descriptors\n",
                s->cfg.lo_hz, s->lo_eff_hz, s->cfg.sample_rate_hz,
                s->grid_actual_hz, s->M, s->M2, s->workers, s->hist_frames,
                s->ble_count, s->bredr_count);
    }
    return 0;

fail:
    if (s->reader_live)
        sample_reader_destroy(&s->rf_reader);
    for (unsigned int k = 0u; k < n_dsp; k++)
        channelizer_slice_destroy(&s->slice_dsp[k]);
    for (unsigned int k = 0u; k < CHANNELIZER_SERVICE_MAX_WORKERS; k++)
        free(s->xpose[k]);
    for (unsigned int j = 0u; j < CHANNELIZER_SERVICE_MAX_SLICES; j++)
        free(s->jobs[j].hist);
    free(s->tail);
    svc_free_dispatcher(&s->out);
    if (s->sync_live)
    {
        pthread_cond_destroy(&s->work_cv);
        pthread_cond_destroy(&s->space_cv);
        pthread_cond_destroy(&s->commit_cv);
        pthread_mutex_destroy(&s->mu);
        pthread_mutex_destroy(&s->out_mu);
    }
    memset(s, 0, sizeof(*s));
    return -1;
}

static int svc_shutdown(const channelizer_service_t *s)
{
    return s->cfg.shutdown &&
           atomic_load_explicit(s->cfg.shutdown, memory_order_acquire) != 0u;
}

/* Timed wait: bounded so a missed wakeup can never hang shutdown. */
static void svc_wait(pthread_cond_t *cv, pthread_mutex_t *mu)
{
    struct timespec ts;
    clock_gettime(CLOCK_REALTIME, &ts);
    ts.tv_nsec += SVC_WAIT_NS;
    if (ts.tv_nsec >= 1000000000L)
    {
        ts.tv_sec++;
        ts.tv_nsec -= 1000000000L;
    }
    pthread_cond_timedwait(cv, mu, &ts);
}

/* ---- feeder ------------------------------------------------------------ */

/* Append samples to the segment history, keeping the last tail_cap. */
static void svc_feeder_append(channelizer_service_t *s,
                              const float complex *in, size_t n)
{
    if (n >= s->tail_cap)
    {
        memcpy(s->tail, &in[n - s->tail_cap],
               s->tail_cap * sizeof(float complex));
        s->tail_n = s->tail_cap;
    }
    else
    {
        size_t keep = s->tail_n;
        if (keep > s->tail_cap - n)
            keep = s->tail_cap - n;
        if (keep > 0u && s->tail_n > keep)
            memmove(s->tail, &s->tail[s->tail_n - keep],
                    keep * sizeof(float complex));
        memcpy(&s->tail[keep], in, n * sizeof(float complex));
        s->tail_n = keep + n;
    }
    s->seg_pos       += n;
    s->expected_base += n;
}

/* Claim a free slice slot. Live: NULL (and a drop) when none is free.
 * Exhaustive: waits; NULL only on shutdown. Assigns the commit sequence. */
static channelizer_slice_job_t *svc_claim_job(channelizer_service_t *s,
                                              unsigned int *idx_out)
{
    channelizer_slice_job_t *job = NULL;
    pthread_mutex_lock(&s->mu);
    while (s->free_n == 0u && s->cfg.exhaustive && !svc_shutdown(s))
        svc_wait(&s->space_cv, &s->mu);
    if (s->free_n > 0u && !svc_shutdown(s))
    {
        unsigned int idx = s->free_stack[--s->free_n];
        job              = &s->jobs[idx];
        job->seq         = s->issue_seq;
        job->done        = 0;
        s->seq_slot[s->issue_seq % s->job_count] = idx;
        s->issue_seq++;
        *idx_out = idx;
    }
    pthread_mutex_unlock(&s->mu);
    return job;
}

/* Hand one slice of an RF block to the workers. Frames are emitted in whole
 * FRAME_GROUPs; the remainder stays pending (in the history tail) and rides
 * along with the next slice. Returns -1 when the feeder must stop
 * (exhaustive + shutdown). */
static int svc_feeder_slice(channelizer_service_t *s, sample_block_t *blk,
                            const float complex *in, size_t n)
{
    const unsigned int G = CHANNELIZER_SERVICE_FRAME_GROUP;
    const uint64_t pos_before = s->seg_pos;
    const uint64_t avail      = (pos_before + n) / s->M2;
    uint64_t emit = ((avail - s->emitted) / G) * G;
    if (emit == 0u)
    {
        /* Less than a whole group so far: only history advances. */
        svc_feeder_append(s, in, n);
        return 0;
    }

    unsigned int idx = 0u;
    channelizer_slice_job_t *job = svc_claim_job(s, &idx);
    if (!job)
    {
        if (s->cfg.exhaustive)
            return -1;
        atomic_fetch_add_explicit(&s->work_dropped, 1ul,
                                  memory_order_relaxed);
        if (s->cfg.debug)
            fprintf(stderr, "[chan_svc] slice dropped: work queue full\n");
        /* The frames are lost, but later slices still see real history and
         * the group alignment is kept. */
        s->emitted += emit;
        svc_feeder_append(s, in, n);
        return 0;
    }

    unsigned int prime = 0u;
    job->hist_n = channelizer_slice_plan_hist(s->M2, s->hist_frames,
                                              s->emitted, pos_before, &prime);
    if (job->hist_n > 0u)
        memcpy(job->hist, &s->tail[s->tail_n - job->hist_n],
               job->hist_n * sizeof(float complex));
    job->prime_frames = prime;
    job->emit_frames  = (unsigned int)emit;
    job->hist_base    = s->seg_base + (s->emitted - prime) * s->M2;
    job->out_base     = s->seg_base + s->emitted * s->M2;
    job->rf           = blk;
    job->in           = in;
    job->n            = n;
    job->outblk       = NULL;
    sample_block_retain(blk);
    s->emitted += emit;
    svc_feeder_append(s, in, n);

    pthread_mutex_lock(&s->mu);
    s->ready[(s->ready_head + s->ready_n) % s->job_count] = idx;
    s->ready_n++;
    pthread_cond_signal(&s->work_cv);
    pthread_cond_broadcast(&s->commit_cv);
    pthread_mutex_unlock(&s->mu);
    return 0;
}

static void *svc_feeder(void *arg)
{
    channelizer_service_t *s = arg;
    for (;;)
    {
        const float complex *in;
        unsigned int in_n;
        uint64_t base;

        /* Raw mode: next() hands out the pool block directly (zero copy);
         * it stays held until the next call, and slices retain it on top. */
        if (sample_reader_next(&s->rf_reader, s->cfg.shutdown, &in, &in_n,
                               &base) != 0)
            break;
        if (in_n == 0u)
            continue;

        /* A radio-side drop leaves a hole in the sample clock: restart the
         * frame grid (and history) instead of splicing across the hole. */
        if (!s->have_segment || base != s->expected_base)
        {
            s->tail_n        = 0u;
            s->seg_pos       = 0u;
            s->seg_base      = base;
            s->emitted       = 0u;
            s->expected_base = base;
            s->have_segment  = 1;
        }

        sample_block_t *blk = s->rf_reader.view_held;
        size_t off = 0u;
        int stop   = 0;
        while (off < in_n && !stop)
        {
            size_t n = in_n - off;
            if (n > s->max_slice)
                n = s->max_slice;
            stop = svc_feeder_slice(s, blk, &in[off], n) != 0;
            off += n;
        }
        if (stop)
            break;
    }
    return NULL;
}

/* ---- workers ----------------------------------------------------------- */

/* Acquire one output block (live: NULL + drop note on exhaustion;
 * exhaustive: wait, NULL only on shutdown). */
static sample_block_t *svc_acquire_out(channelizer_service_t *s)
{
    sample_block_t *b;
    pthread_mutex_lock(&s->out_mu);
    b = s->cfg.exhaustive
        ? sample_dispatcher_acquire_blocking(s->out, s->cfg.shutdown)
        : sample_dispatcher_acquire_block(s->out);
    if (!b && !s->cfg.exhaustive)
        sample_dispatcher_note_drop(s->out, s->cfg.debug);
    pthread_mutex_unlock(&s->out_mu);
    return b;
}

/* Frame-major src[f*M + b] -> channel-major dst[b*F + f], in tiles of
 * SVC_XPOSE_TILE frames so each tile of the source stays in L1. */
#define SVC_XPOSE_TILE 16u
static void svc_transpose(const float complex *restrict src,
                          float complex *restrict dst,
                          unsigned int F, unsigned int M)
{
    for (unsigned int f0 = 0u; f0 < F; f0 += SVC_XPOSE_TILE)
    {
        const unsigned int f1 =
            f0 + SVC_XPOSE_TILE < F ? f0 + SVC_XPOSE_TILE : F;
        for (unsigned int b = 0u; b < M; b++)
        {
            float complex *d = &dst[(size_t)b * F];
            for (unsigned int f = f0; f < f1; f++)
                d[f] = src[(size_t)f * M + b];
        }
    }
}

static void *svc_worker(void *arg)
{
    channelizer_service_t *s;
    unsigned int w;
    {
        typeof(((channelizer_service_t *)0)->worker_ctx[0]) *ctx = arg;
        s = ctx->svc;
        w = ctx->index;
    }
    channelizer_slice_t *dsp = &s->slice_dsp[w];
    const unsigned int M = s->M;

    for (;;)
    {
        pthread_mutex_lock(&s->mu);
        while (s->ready_n == 0u && !svc_shutdown(s))
            svc_wait(&s->work_cv, &s->mu);
        if (svc_shutdown(s))
        {
            pthread_mutex_unlock(&s->mu);
            break;
        }
        unsigned int idx = s->ready[s->ready_head];
        s->ready_head    = (s->ready_head + 1u) % s->job_count;
        s->ready_n--;
        pthread_mutex_unlock(&s->mu);

        channelizer_slice_job_t *job = &s->jobs[idx];

        sample_block_t *ob = svc_acquire_out(s);
        if (ob)
        {
            channelizer_slice_execute(dsp, job->hist, job->hist_n, job->in,
                                      job->n, job->hist_base,
                                      job->prime_frames, job->emit_frames,
                                      s->xpose[w]);
            svc_transpose(s->xpose[w], ob->samples, job->emit_frames, M);
            ob->num_samples       = (unsigned int)((size_t)job->emit_frames * M);
            /* RF index of the first emitted frame's first input sample. */
            ob->block_base_sample = job->out_base;
        }

        sample_block_release(job->rf);

        pthread_mutex_lock(&s->mu);
        job->rf     = NULL;
        job->outblk = ob;
        job->done   = 1;
        pthread_cond_broadcast(&s->commit_cv);
        pthread_mutex_unlock(&s->mu);
    }
    return NULL;
}

/* ---- committer --------------------------------------------------------- */

/* Single producer on the output dispatcher: pushes slices in sequence. */
static void *svc_committer(void *arg)
{
    channelizer_service_t *s = arg;
    for (;;)
    {
        pthread_mutex_lock(&s->mu);
        unsigned int idx = 0u;
        for (;;)
        {
            if (svc_shutdown(s))
            {
                pthread_mutex_unlock(&s->mu);
                return NULL;
            }
            if (s->next_commit < s->issue_seq)
            {
                idx = s->seq_slot[s->next_commit % s->job_count];
                if (s->jobs[idx].done)
                    break;
            }
            svc_wait(&s->commit_cv, &s->mu);
        }
        channelizer_slice_job_t *job = &s->jobs[idx];
        sample_block_t *ob = job->outblk;
        job->outblk = NULL;
        pthread_mutex_unlock(&s->mu);

        int stop = 0;
        if (ob)
        {
            if (!s->cfg.exhaustive)
            {
                sample_dispatcher_push_block(s->out, ob);
                sample_block_release(ob);
            }
            else
            {
                sample_dispatcher_push_blocking(s->out, ob, s->cfg.shutdown);
                sample_block_release(ob);
                stop = svc_shutdown(s);
            }
        }

        pthread_mutex_lock(&s->mu);
        job->done = 0;
        s->free_stack[s->free_n++] = idx;
        s->next_commit++;
        pthread_cond_broadcast(&s->space_cv);
        pthread_mutex_unlock(&s->mu);
        if (stop)
            return NULL;
    }
}

/* ---- lifecycle --------------------------------------------------------- */

int channelizer_service_start(channelizer_service_t *s)
{
    if (!s || s->running || s->M == 0u || !s->cfg.shutdown)
        return -1;

    if (pthread_create(&s->committer_thread, NULL, svc_committer, s) != 0)
        return -1;
    s->committer_started = 1;

    for (unsigned int k = 0u; k < s->workers; k++)
    {
        s->worker_ctx[k].svc   = s;
        s->worker_ctx[k].index = k;
        if (pthread_create(&s->worker_threads[k], NULL, svc_worker,
                           &s->worker_ctx[k]) != 0)
        {
            s->running = 1; /* let stop() join what exists */
            channelizer_service_stop(s);
            return -1;
        }
        s->threads_started++;
    }
    if (pthread_create(&s->feeder_thread, NULL, svc_feeder, s) != 0)
    {
        s->running = 1;
        channelizer_service_stop(s);
        return -1;
    }
    s->feeder_started = 1;
    s->running        = 1;
    return 0;
}

/* After all threads are joined: drop every in-flight block reference so the
 * pools quiesce, and reset the slice bookkeeping. */
static void svc_flush_jobs(channelizer_service_t *s)
{
    for (unsigned int j = 0u; j < s->job_count; j++)
    {
        channelizer_slice_job_t *job = &s->jobs[j];
        if (job->rf)
            sample_block_release(job->rf);
        if (job->outblk)
            sample_block_release(job->outblk);
        job->rf     = NULL;
        job->outblk = NULL;
        job->done   = 0;
    }
    s->free_n = 0u;
    for (unsigned int j = 0u; j < s->job_count; j++)
        s->free_stack[s->free_n++] = s->job_count - 1u - j;
    s->ready_head = s->ready_n = 0u;
    s->issue_seq = s->next_commit = 0u;
}

void channelizer_service_stop(channelizer_service_t *s)
{
    if (!s)
        return;
    if (!s->running && !s->feeder_started && !s->committer_started &&
        s->threads_started == 0u)
        return;

    /* Request stop so waiters unblock, then wake and join. Setting the
     * owner's flag mirrors session_request_stop; the session is tearing
     * down whenever this runs. */
    if (s->cfg.shutdown)
        atomic_store_explicit((_Atomic unsigned int *)s->cfg.shutdown, 1u,
                              memory_order_release);
    channelizer_service_signal(s);
    if (s->feeder_started)
        pthread_join(s->feeder_thread, NULL);
    for (unsigned int k = 0u; k < s->threads_started; k++)
        pthread_join(s->worker_threads[k], NULL);
    if (s->committer_started)
        pthread_join(s->committer_thread, NULL);
    s->feeder_started    = 0;
    s->committer_started = 0;
    s->threads_started   = 0u;
    s->running           = 0;
    svc_flush_jobs(s);
}

void channelizer_service_signal(channelizer_service_t *s)
{
    if (!s)
        return;
    if (s->sync_live)
    {
        pthread_mutex_lock(&s->mu);
        pthread_cond_broadcast(&s->work_cv);
        pthread_cond_broadcast(&s->space_cv);
        pthread_cond_broadcast(&s->commit_cv);
        pthread_mutex_unlock(&s->mu);
    }
    if (s->reader_live)
        sample_reader_signal(&s->rf_reader);
}

size_t channelizer_service_dispatcher_count(
    const channelizer_service_t *s)
{
    return (s && s->out) ? 1u : 0u;
}

sample_dispatcher_t *channelizer_service_dispatcher_at(
    const channelizer_service_t *s, size_t i)
{
    return (s && i == 0u) ? s->out : NULL;
}

unsigned int channelizer_service_worker_count(const channelizer_service_t *s)
{
    return s ? s->workers : 0u;
}

sample_dispatcher_t *channelizer_service_out(const channelizer_service_t *s)
{
    return s ? s->out : NULL;
}

unsigned long channelizer_service_work_dropped(const channelizer_service_t *s)
{
    return s ? atomic_load_explicit(
                   (_Atomic unsigned long *)&s->work_dropped,
                   memory_order_relaxed)
             : 0ul;
}

size_t channelizer_service_get_bredr_count(const channelizer_service_t *s)
{
    return s ? s->bredr_count : 0u;
}

size_t channelizer_service_get_ble_count(const channelizer_service_t *s)
{
    return s ? s->ble_count : 0u;
}

uint32_t channelizer_service_bredr_center(const channelizer_service_t *s,
                                          size_t idx)
{
    if (!s || idx >= s->bredr_count)
        return 0u;
    return s->bredr_desc[idx].center_hz;
}

uint32_t channelizer_service_ble_center(const channelizer_service_t *s,
                                        size_t idx)
{
    if (!s || idx >= s->ble_count)
        return 0u;
    return s->ble_desc[idx].center_hz;
}

static int svc_reader_init_from(const channelizer_channel_t *d,
                                sample_reader_t *reader)
{
    if (!d || !reader || !d->dispatcher)
        return -1;
    if (sample_reader_init(reader, d->dispatcher) != 0)
        return -1;
    if (sample_reader_configure_view(reader, d->bin, d->M, d->stride,
                                     d->input_decimation,
                                     CHANNELIZER_BANK_OUTPUT_RATE_HZ,
                                     d->center_hz, d->rssi_cal_db) != 0)
    {
        sample_reader_destroy(reader);
        return -1;
    }
    return 0;
}

int channelizer_service_bredr_reader_init(channelizer_service_t *s,
                                          size_t idx,
                                          sample_reader_t *reader)
{
    if (!s || idx >= s->bredr_count || !reader)
        return -1;
    return svc_reader_init_from(&s->bredr_desc[idx], reader);
}

int channelizer_service_ble_reader_init(channelizer_service_t *s,
                                        size_t idx,
                                        sample_reader_t *reader)
{
    if (!s || idx >= s->ble_count || !reader)
        return -1;
    return svc_reader_init_from(&s->ble_desc[idx], reader);
}

void channelizer_service_destroy(channelizer_service_t *s)
{
    if (!s)
        return;
    channelizer_service_stop(s);
    if (s->reader_live)
    {
        sample_reader_destroy(&s->rf_reader);
        s->reader_live = 0;
    }
    if (s->dsps_live)
    {
        for (unsigned int k = 0u; k < s->workers; k++)
            channelizer_slice_destroy(&s->slice_dsp[k]);
        s->dsps_live = 0;
    }
    for (unsigned int k = 0u; k < CHANNELIZER_SERVICE_MAX_WORKERS; k++)
    {
        free(s->xpose[k]);
        s->xpose[k] = NULL;
    }
    for (unsigned int j = 0u; j < CHANNELIZER_SERVICE_MAX_SLICES; j++)
        free(s->jobs[j].hist);
    free(s->tail);
    svc_free_dispatcher(&s->out);
    if (s->sync_live)
    {
        pthread_cond_destroy(&s->work_cv);
        pthread_cond_destroy(&s->space_cv);
        pthread_cond_destroy(&s->commit_cv);
        pthread_mutex_destroy(&s->mu);
        pthread_mutex_destroy(&s->out_mu);
    }
    memset(s, 0, sizeof(*s));
}

/**
 * @file bredr_active_info.c
 * @brief Active Info Collection worker (see bredr_active_info.h).
 */

#include "bredr_active_info.h"

#include <pthread.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#include "bredr_codec.h"
#include "hci_raw.h"

#define DEFAULT_MAX_ATTEMPTS 8u
#define DEFAULT_STALE_MS 300000.0
#define MAX_TARGETS 256u
#define IDLE_WAIT_MS 1000.0

_Static_assert(BREDR_REMOTE_HAVE_NAME == HCI_INFO_NAME &&
               BREDR_REMOTE_HAVE_FEATURES == HCI_INFO_FEATURES &&
               BREDR_REMOTE_HAVE_VERSION == HCI_INFO_VERSION &&
               BREDR_REMOTE_HAVE_EXT_FEATURES == HCI_INFO_EXT_FEATURES,
               "remote-info bits must match HCI_INFO_*");
_Static_assert(BREDR_REMOTE_FEATURE_PAGES == HCI_INFO_MAX_PAGES,
               "feature page counts must match");

typedef struct {
    uint32_t lap;
    uint8_t uap;
    int state;            /* bredr_remote_info_state_t */
    int superseded;       /* a newer UAP took over this LAP */
    unsigned int attempts;
    double next_ms;       /* earliest next query */
    double last_seen_ms;
    hci_remote_info_t info;
} target_t;

struct bredr_active_info {
    bredr_active_info_config_t cfg;
    pthread_mutex_t lock;
    pthread_cond_t cond;
    pthread_t thread;
    int thread_started;
    int stop;
    target_t *targets;
    size_t count;
};

static double mono_ms(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (double)ts.tv_sec * 1e3 + (double)ts.tv_nsec / 1e6;
}

static double now_ms(const bredr_active_info_t *s)
{
    return s->cfg.clock ? s->cfg.clock(s->cfg.clock_ctx) : mono_ms();
}

double bredr_active_info_backoff_ms(unsigned int attempts)
{
    static const double steps[] = {5000.0, 15000.0, 30000.0, 60000.0};
    if (attempts == 0u)
        return 0.0;
    if (attempts <= sizeof(steps) / sizeof(steps[0]))
        return steps[attempts - 1u];
    return 120000.0;
}

/* Copy at most cap-1 bytes without splitting a UTF-8 sequence. */
static void copy_utf8(char *dst, size_t cap, const char *src)
{
    size_t n = strlen(src);
    if (n >= cap)
    {
        n = cap - 1u;
        while (n > 0u && ((unsigned char)src[n] & 0xC0u) == 0x80u)
            n--; /* src[n] is a continuation byte: back up to its lead */
    }
    memcpy(dst, src, n);
    dst[n] = '\0';
}

static const char *step_name(uint32_t step)
{
    switch (step)
    {
    case HCI_INFO_NAME: return "name";
    case HCI_INFO_FEATURES: return "connect/features";
    case HCI_INFO_VERSION: return "version";
    case HCI_INFO_EXT_FEATURES: return "ext features";
    default: return "query";
    }
}

void bredr_active_info_to_remote(const hci_remote_info_t *src, int state,
                                 unsigned int attempts, bredr_remote_info_t *dst)
{
    memset(dst, 0, sizeof(*dst));
    dst->state = state;
    dst->attempts = attempts;
    if (!src)
        return;
    dst->have = src->done & HCI_INFO_ALL;
    copy_utf8(dst->name, sizeof(dst->name), src->name);
    dst->lmp_version = src->lmp_version;
    dst->lmp_subversion = src->lmp_subversion;
    dst->manufacturer = src->manufacturer;
    memcpy(dst->features, src->features, sizeof(dst->features));
    dst->pages_valid = src->pages_valid;
    dst->max_page = src->max_page;
    if (src->last_status != 0u)
        snprintf(dst->last_error, sizeof(dst->last_error), "%s: %s",
                 step_name(src->last_failed_step), hci_status_str(src->last_status));
}

static void publish(bredr_active_info_t *s, const target_t *t)
{
    if (!s->cfg.sink)
        return;
    bredr_remote_info_t ri;
    bredr_active_info_to_remote(&t->info, t->state, t->attempts, &ri);
    s->cfg.sink(s->cfg.sink_ctx, t->lap, t->uap, &ri);
}

static void logf_line(bredr_active_info_t *s, const char *fmt, ...)
    __attribute__((format(printf, 2, 3)));
static void logf_line(bredr_active_info_t *s, const char *fmt, ...)
{
    if (!s->cfg.log)
        return;
    char line[256];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(line, sizeof(line), fmt, ap);
    va_end(ap);
    s->cfg.log(s->cfg.log_ctx, line);
}

static uint32_t wanted(const bredr_active_info_t *s, const target_t *t)
{
    return hci_info_missing(&t->info) & s->cfg.allowed_steps;
}

/* Due target with the earliest deadline, or NULL; *next_out = soonest
 * future deadline among eligible targets (caller holds the lock). */
static target_t *pick_due(bredr_active_info_t *s, double now, double *next_out)
{
    target_t *best = NULL;
    double next = now + IDLE_WAIT_MS;
    for (size_t i = 0; i < s->count; i++)
    {
        target_t *t = &s->targets[i];
        if (t->state != BREDR_REMOTE_INFO_PENDING || t->superseded)
            continue;
        if (now - t->last_seen_ms > s->cfg.stale_ms)
            continue; /* paused until the piconet is heard again */
        if (t->next_ms <= now)
        {
            if (!best || t->next_ms < best->next_ms)
                best = t;
        }
        else if (t->next_ms < next)
            next = t->next_ms;
    }
    if (next_out)
        *next_out = next;
    return best;
}

/* Run one due query: unlock around the I/O, then record the outcome.
 * Caller holds the lock; returns with it held. */
static void run_one(bredr_active_info_t *s, target_t *t)
{
    const uint32_t lap = t->lap;
    const uint8_t uap = t->uap;
    const uint32_t want = wanted(s, t);
    hci_remote_info_t info = t->info;
    t->state = BREDR_REMOTE_INFO_QUERYING;
    target_t snap = *t;
    pthread_mutex_unlock(&s->lock);

    publish(s, &snap);
    hci_bdaddr_t a = hci_bdaddr_make(lap, uap, 0u);
    char addr[18];
    hci_bdaddr_format(&a, addr, sizeof(addr));
    info.last_status = 0u;
    info.last_failed_step = 0u;
    uint32_t got = s->cfg.query ? s->cfg.query(s->cfg.query_ctx, lap, uap, want, &info) : 0u;

    pthread_mutex_lock(&s->lock);
    /* The table may have grown (realloc): find the target again. */
    t = NULL;
    for (size_t i = 0; i < s->count; i++)
        if (s->targets[i].lap == lap && s->targets[i].uap == uap)
            t = &s->targets[i];
    if (!t)
        return;
    t->info = info;
    t->attempts++;
    const double now = now_ms(s);
    if (wanted(s, t) == 0u)
        t->state = BREDR_REMOTE_INFO_COMPLETE;
    else if (t->attempts >= s->cfg.max_attempts || s->stop)
        t->state = BREDR_REMOTE_INFO_GAVE_UP;
    else
    {
        t->state = BREDR_REMOTE_INFO_PENDING;
        t->next_ms = now + bredr_active_info_backoff_ms(t->attempts);
    }
    snap = *t;
    pthread_mutex_unlock(&s->lock);

    if (info.last_status != 0u)
        logf_line(s, "active info %s attempt %u: got 0x%X, %s failed (%s)%s", addr,
                  snap.attempts, got, step_name(info.last_failed_step),
                  hci_status_str(info.last_status),
                  snap.state == BREDR_REMOTE_INFO_PENDING ? ", will retry" : "");
    else
        logf_line(s, "active info %s attempt %u: got 0x%X%s", addr, snap.attempts, got,
                  snap.state == BREDR_REMOTE_INFO_COMPLETE ? " (complete)" : "");
    publish(s, &snap);
    pthread_mutex_lock(&s->lock);
}

static void *worker_main(void *arg)
{
    bredr_active_info_t *s = (bredr_active_info_t *)arg;
    pthread_mutex_lock(&s->lock);
    while (!s->stop)
    {
        double next;
        target_t *t = pick_due(s, now_ms(s), &next);
        if (t)
        {
            run_one(s, t);
            continue;
        }
        double wait = next - now_ms(s);
        if (wait < 10.0)
            wait = 10.0;
        struct timespec ts;
        clock_gettime(CLOCK_REALTIME, &ts);
        long long ns = (long long)ts.tv_nsec + (long long)(wait * 1e6);
        ts.tv_sec += (time_t)(ns / 1000000000LL);
        ts.tv_nsec = (long)(ns % 1000000000LL);
        pthread_cond_timedwait(&s->cond, &s->lock, &ts);
    }
    pthread_mutex_unlock(&s->lock);
    return NULL;
}

bredr_active_info_t *bredr_active_info_create(const bredr_active_info_config_t *cfg)
{
    if (!cfg)
        return NULL;
    bredr_active_info_t *s = (bredr_active_info_t *)calloc(1, sizeof(*s));
    if (!s)
        return NULL;
    s->cfg = *cfg;
    if (s->cfg.max_attempts == 0u)
        s->cfg.max_attempts = DEFAULT_MAX_ATTEMPTS;
    if (s->cfg.stale_ms <= 0.0)
        s->cfg.stale_ms = DEFAULT_STALE_MS;
    s->cfg.allowed_steps &= HCI_INFO_ALL;
    s->targets = (target_t *)calloc(MAX_TARGETS, sizeof(target_t));
    if (!s->targets)
    {
        free(s);
        return NULL;
    }
    pthread_mutex_init(&s->lock, NULL);
    pthread_cond_init(&s->cond, NULL);
    if (!s->cfg.inline_mode)
    {
        s->thread_started = pthread_create(&s->thread, NULL, worker_main, s) == 0;
        if (!s->thread_started)
        {
            bredr_active_info_free(s);
            return NULL;
        }
    }
    return s;
}

void bredr_active_info_free(bredr_active_info_t *s)
{
    if (!s)
        return;
    pthread_mutex_lock(&s->lock);
    s->stop = 1;
    pthread_cond_signal(&s->cond);
    pthread_mutex_unlock(&s->lock);
    if (s->cfg.cancel)
        s->cfg.cancel(s->cfg.query_ctx);
    if (s->thread_started)
        pthread_join(s->thread, NULL);
    pthread_cond_destroy(&s->cond);
    pthread_mutex_destroy(&s->lock);
    free(s->targets);
    free(s);
}

void bredr_active_info_observe(bredr_active_info_t *s, uint32_t lap, uint8_t uap,
                               int uap_valid)
{
    if (!s)
        return;
    lap &= BREDR_LAP_MASK;
    if (bredr_lap_is_inquiry(lap))
        return;
    pthread_mutex_lock(&s->lock);
    const double now = now_ms(s);
    target_t *found = NULL;
    for (size_t i = 0; i < s->count; i++)
    {
        target_t *t = &s->targets[i];
        if (t->lap != lap)
            continue;
        if (t->uap == uap)
            found = t;
        t->last_seen_ms = now; /* the piconet is alive, whatever its UAP */
    }
    if (found && found->superseded && uap_valid)
    {
        /* Back to an earlier UAP: it is current again. */
        for (size_t i = 0; i < s->count; i++)
            if (s->targets[i].lap == lap)
                s->targets[i].superseded = &s->targets[i] != found;
        target_t snap = *found;
        pthread_cond_signal(&s->cond);
        pthread_mutex_unlock(&s->lock);
        publish(s, &snap);
        if (s->cfg.inline_mode)
            bredr_active_info_poll(s);
        return;
    }
    if (found || !uap_valid || s->count >= MAX_TARGETS || s->stop)
    {
        pthread_mutex_unlock(&s->lock);
        return;
    }

    for (size_t i = 0; i < s->count; i++)
        if (s->targets[i].lap == lap)
            s->targets[i].superseded = 1;
    target_t *t = &s->targets[s->count++];
    memset(t, 0, sizeof(*t));
    t->lap = lap;
    t->uap = uap;
    t->last_seen_ms = now;
    t->next_ms = now;
    if (s->cfg.allowed_steps == 0u)
        t->state = BREDR_REMOTE_INFO_GAVE_UP;
    else
        t->state = BREDR_REMOTE_INFO_PENDING;
    target_t snap = *t;
    pthread_cond_signal(&s->cond);
    pthread_mutex_unlock(&s->lock);

    publish(s, &snap);
    if (s->cfg.inline_mode)
        bredr_active_info_poll(s);
}

void bredr_active_info_poll(bredr_active_info_t *s)
{
    if (!s || !s->cfg.inline_mode)
        return;
    pthread_mutex_lock(&s->lock);
    target_t *t;
    while (!s->stop && (t = pick_due(s, now_ms(s), NULL)) != NULL)
        run_one(s, t);
    pthread_mutex_unlock(&s->lock);
}

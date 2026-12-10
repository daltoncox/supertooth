/**
 * @file time_util.h
 * @brief Clock helpers shared across the core (all header-only).
 */

#ifndef TIME_UTIL_H
#define TIME_UTIL_H

#include <stdint.h>
#include <sys/time.h>
#include <time.h>

#define TIME_NS_PER_SEC 1000000000ull

/** Monotonic nanoseconds (pacing and timeouts). */
static inline uint64_t mono_ns(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * TIME_NS_PER_SEC + (uint64_t)ts.tv_nsec;
}

/** Wall-clock milliseconds since the Unix epoch (first/last-seen stamps). */
static inline uint64_t now_ms(void)
{
    struct timeval tv;
    gettimeofday(&tv, NULL);
    return (uint64_t)tv.tv_sec * 1000u + (uint64_t)tv.tv_usec / 1000u;
}

/** Absolute CLOCK_REALTIME deadline @p ns from now, for
 * pthread_cond_timedwait(). */
static inline struct timespec deadline_after_ns(long ns)
{
    struct timespec ts;
    clock_gettime(CLOCK_REALTIME, &ts);
    ts.tv_nsec += ns;
    ts.tv_sec += ts.tv_nsec / (long)TIME_NS_PER_SEC;
    ts.tv_nsec %= (long)TIME_NS_PER_SEC;
    return ts;
}

#endif /* TIME_UTIL_H */

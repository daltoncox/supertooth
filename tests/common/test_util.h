/**
 * @file test_util.h
 * @brief Shared fixtures for the plain-executable tests: a deterministic
 *        LCG, sleeps, temp paths, and synthetic WAV capture writing.
 */
#ifndef SUPERTOOTH_TEST_UTIL_H
#define SUPERTOOTH_TEST_UTIL_H

#include <complex.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <time.h>
#include <unistd.h>

#include "wav.h"

/* Numerical Recipes LCG; returns the top 24 bits of the new state. */
static inline uint32_t test_lcg_next(uint32_t *state)
{
    *state = *state * 1664525u + 1013904223u;
    return *state >> 8;
}

static inline void test_sleep_ms(long ms)
{
    struct timespec ts = {.tv_sec = ms / 1000L,
                          .tv_nsec = (ms % 1000L) * 1000000L};
    nanosleep(&ts, NULL);
}

/* Per-process scratch file path "<$TMPDIR|/tmp>/<stem>_<pid>.wav". */
static inline void test_tmp_path(char *buf, size_t len, const char *stem)
{
    const char *dir = getenv("TMPDIR");
    if (!dir || !dir[0])
        dir = "/tmp";
    snprintf(buf, len, "%s/%s_%d.wav", dir, stem, (int)getpid());
}

/* Produces fixture sample i. */
typedef float complex (*test_sample_fn)(size_t i, void *ctx);

/* Write a `frames`-long S16 WAV capture whose samples come from `gen`.
 * Returns 0 on success. */
static inline int test_write_wav_fixture(const char *path, uint32_t rate_hz,
                                         uint64_t lo_hz, size_t frames,
                                         test_sample_fn gen, void *ctx)
{
    enum { CHUNK = 8192 };
    static float complex tx[CHUNK];
    wav_writer_t w;
    if (wav_write_open(path, rate_hz, WAV_SAMP_S16, lo_hz, &w) != 0)
        return -1;
    int rc = 0;
    for (size_t pos = 0u; pos < frames && rc == 0; pos += CHUNK)
    {
        size_t n = frames - pos > CHUNK ? CHUNK : frames - pos;
        for (size_t i = 0u; i < n; i++)
            tx[i] = gen(pos + i, ctx);
        rc = wav_write_frames(&w, tx, n);
    }
    if (wav_write_close(&w) != 0)
        rc = -1;
    return rc;
}

#endif /* SUPERTOOTH_TEST_UTIL_H */

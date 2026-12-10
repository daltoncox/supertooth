/**
 * @file test_assert.h
 * @brief Minimal shared assertion helpers for the plain-executable tests.
 *
 * Every test is a standalone program returning 0 on success. Checks never
 * abort: they log the failure, bump g_failures, and keep going so one run
 * reports every broken expectation. Finish main() with
 * `return test_finish("test_name");`.
 */
#ifndef SUPERTOOTH_TEST_ASSERT_H
#define SUPERTOOTH_TEST_ASSERT_H

#include <stdint.h>
#include <stdio.h>

static int g_failures = 0;

/* Plain boolean check; logs the stringified condition. */
#define TEST_ASSERT(cond)                                                     \
    do {                                                                      \
        if (!(cond)) {                                                        \
            fprintf(stderr, "ASSERT FAILED %s:%d: %s\n", __FILE__, __LINE__,  \
                    #cond);                                                   \
            g_failures++;                                                     \
        }                                                                     \
    } while (0)

/* Boolean check with a printf-style diagnostic. */
#define CHECK(cond, ...)                                                      \
    do {                                                                      \
        if (!(cond)) {                                                        \
            printf("FAIL %s:%d ", __FILE__, __LINE__);                        \
            printf(__VA_ARGS__);                                              \
            printf("\n");                                                     \
            g_failures++;                                                     \
        }                                                                     \
    } while (0)

/* Named boolean check (used by table-style tests). */
#define CHECK_TRUE(name, cond)                                                \
    do {                                                                      \
        if (!(cond)) {                                                        \
            printf("FAIL %-52s condition false\n", (name));                   \
            g_failures++;                                                     \
        }                                                                     \
    } while (0)

/* Named integer equality check. */
#define CHECK_U64(name, actual, expected)                                     \
    do {                                                                      \
        uint64_t a_ = (uint64_t)(actual), e_ = (uint64_t)(expected);          \
        if (a_ != e_) {                                                       \
            printf("FAIL %-34s expected %llu got %llu\n", (name),             \
                   (unsigned long long)e_, (unsigned long long)a_);           \
            g_failures++;                                                     \
        }                                                                     \
    } while (0)

/* Print the verdict and return the process exit code. */
static inline int test_finish(const char *test_name)
{
    if (g_failures) {
        fprintf(stderr, "%s: %d failure(s)\n", test_name, g_failures);
        return 1;
    }
    printf("%s: ok\n", test_name);
    return 0;
}

#endif /* SUPERTOOTH_TEST_ASSERT_H */

/**
 * @file flag_util.h
 * @brief Cross-thread stop/shutdown flag helpers (header-only).
 */

#ifndef FLAG_UTIL_H
#define FLAG_UTIL_H

#include <stdatomic.h>
#include <stdbool.h>

/** True once @p flag has been raised (acquire load). A NULL flag is never
 *  set. */
static inline bool flag_is_set(const _Atomic unsigned int *flag)
{
    return flag && atomic_load_explicit(flag, memory_order_acquire) != 0u;
}

#endif /* FLAG_UTIL_H */

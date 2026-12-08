/**
 * @file registry_util.h
 * @brief Table helpers shared by the BLE and BR/EDR registries.
 *
 * Neither helper locks: callers hold their registry's mutex.
 */

#ifndef REGISTRY_UTIL_H
#define REGISTRY_UTIL_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** Largest first-sight tally. Storage is inline so the junk path
 * (thousands of false-positive keys per second) never touches the heap. */
#define REGISTRY_PENDING_MAX 1024u

typedef struct {
    uint32_t key;
    unsigned long count;
    uint64_t seq; /**< last-seen order, for least-recently-seen eviction */
} registry_pending_entry_t;

/** Bounded tally of keys (access addresses, LAPs) not yet promoted to a
 * table entry. */
typedef struct {
    registry_pending_entry_t items[REGISTRY_PENDING_MAX];
    size_t count;
    size_t cap;
    uint64_t seq;
} registry_pending_t;

/** Empty the tally and bound it to @p cap keys (clamped to
 * REGISTRY_PENDING_MAX). */
void registry_pending_init(registry_pending_t *p, size_t cap);

/** Count one sighting of @p key, evicting the least recently seen key when
 * full. Returns the key's tally. */
unsigned long registry_pending_bump(registry_pending_t *p, uint32_t key);

/** Drop @p key from the tally (no-op when absent). */
void registry_pending_forget(registry_pending_t *p, uint32_t key);

/** Make room for one more element in a calloc-style array of @p elem bytes,
 * doubling from @p init_cap; new slots are zeroed. Returns 0 on success, -1
 * when the allocation fails. */
int registry_grow(void **arr, size_t *cap, size_t count, size_t elem,
                  size_t init_cap);

#ifdef __cplusplus
}
#endif

#endif /* REGISTRY_UTIL_H */

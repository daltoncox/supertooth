/**
 * @file registry_util.c
 * @brief Table helpers shared by the registries (see registry_util.h).
 */

#include "registry_util.h"

#include <stdlib.h>
#include <string.h>

static size_t pending_index(const registry_pending_t *p, uint32_t key)
{
    for (size_t i = 0; i < p->count; i++)
        if (p->items[i].key == key)
            return i;
    return p->count;
}

static void pending_remove(registry_pending_t *p, size_t idx)
{
    p->items[idx] = p->items[p->count - 1u];
    p->count--;
}

void registry_pending_init(registry_pending_t *p, size_t cap)
{
    p->count = 0u;
    p->seq = 0u;
    p->cap = (cap == 0u || cap > REGISTRY_PENDING_MAX) ? REGISTRY_PENDING_MAX : cap;
}

unsigned long registry_pending_bump(registry_pending_t *p, uint32_t key)
{
    size_t idx = pending_index(p, key);
    if (idx < p->count)
    {
        p->items[idx].count++;
        p->items[idx].seq = ++p->seq;
        return p->items[idx].count;
    }
    if (p->count >= p->cap)
    {
        size_t victim = 0u;
        for (size_t i = 1; i < p->count; i++)
            if (p->items[i].seq < p->items[victim].seq)
                victim = i;
        pending_remove(p, victim);
    }
    registry_pending_entry_t *e = &p->items[p->count++];
    e->key = key;
    e->count = 1u;
    e->seq = ++p->seq;
    return 1u;
}

void registry_pending_forget(registry_pending_t *p, uint32_t key)
{
    size_t idx = pending_index(p, key);
    if (idx < p->count)
        pending_remove(p, idx);
}

int registry_grow(void **arr, size_t *cap, size_t count, size_t elem,
                  size_t init_cap)
{
    if (count < *cap)
        return 0;
    size_t new_cap = *cap ? *cap * 2u : init_cap;
    void *na = realloc(*arr, new_cap * elem);
    if (!na)
        return -1;
    memset((char *)na + *cap * elem, 0, (new_cap - *cap) * elem);
    *arr = na;
    *cap = new_cap;
    return 0;
}

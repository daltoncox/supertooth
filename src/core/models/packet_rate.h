/**
 * @file packet_rate.h
 * @brief Packets-per-second for a registry entity: counts in whole-second
 *        buckets of the caller's own time base (BLE: wall clock, BR/EDR:
 *        receiver slot clock), reporting the last completed second.
 *
 * Kept in the registries so every view reads the same number, and so the
 * rate follows the capture's time rather than how often a view polls.
 */
#ifndef PACKET_RATE_H
#define PACKET_RATE_H

#include <stdint.h>

typedef struct
{
    uint64_t sec;  /**< second index of the current bucket */
    uint32_t cur;  /**< packets in second `sec` so far */
    uint32_t prev; /**< packets in second `sec - 1` */
} packet_rate_t;

/** Count one packet received during second @p sec. */
static inline void packet_rate_add(packet_rate_t *r, uint64_t sec)
{
    if (sec == r->sec)
    {
        r->cur++;
    }
    else if (sec > r->sec)
    {
        r->prev = (sec == r->sec + 1u) ? r->cur : 0u;
        r->cur = 1u;
        r->sec = sec;
    }
    else if (sec + 1u == r->sec)
    {
        r->prev++; /* slightly out of order: still the previous second */
    }
}

/** Packets during the last completed second before @p now_sec. */
static inline uint32_t packet_rate_get(const packet_rate_t *r, uint64_t now_sec)
{
    if (r->sec == now_sec)
        return r->prev;
    if (r->sec + 1u == now_sec)
        return r->cur;
    return 0u;
}

#endif /* PACKET_RATE_H */

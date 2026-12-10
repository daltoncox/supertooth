/**
 * @file bredr_clock_recovery.h
 * @brief BR/EDR UAP / CLK1-6 clock recovery and tracking.
 *
 * Recovery orchestration (the 64 CLK1-6 candidate solve) and ongoing clock
 * tracking, built on the bredr_codec primitives. Every function operates on
 * a bredr_link_t, which owns the working state and the tracked clock_offset.
 *
 * The single entry point is bredr_recovery_process(): while the link has no
 * confirmed clock it acquires the UAP and clock offset, and once those are
 * known it merely tracks and corrects for clock drift.
 */

#ifndef BREDR_CLOCK_RECOVERY_H
#define BREDR_CLOCK_RECOVERY_H

#include <stdint.h>

#include "bredr_link.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Reset the acquisition working state (and only that) of a link.
 *
 * Clears the recovery candidates, tentative UAP/clock fields and clock_offset.
 * The ring buffer, statistics and confirmed clock lock are preserved; callers
 * that want a full reset should instead re-initialise the link.
 */
void bredr_recovery_reset(bredr_link_t *link);

/**
 * @brief Drive UAP/clock recovery for a single received event.
 *
 * While the link has no confirmed clock it acquires the UAP and clock
 * offset (bredr_link_set_uap() is called once both are found).  Once the
 * UAP and clock offset are known this function only tracks clock drift,
 * correcting the tracked clock_offset when the two clocks have drifted.
 *
 * @return non-zero if the clock is locked for this packet: acquired, or
 *         while tracking the HEC validated on the tracked clock (including
 *         the packet that confirms a drift). An unconfirmed +-1/+-2 slot hit
 *         returns 0, so callers can attribute roles/LT_ADDR safely.
 */
int bredr_recovery_process(bredr_link_t *link,
                           const bredr_event_t *event);

#ifdef __cplusplus
}
#endif

#endif /* BREDR_CLOCK_RECOVERY_H */

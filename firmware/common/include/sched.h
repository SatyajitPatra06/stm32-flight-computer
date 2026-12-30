/* Periodic slot for rate-scheduling CAN telemetry. Uses unsigned
 * millisecond arithmetic so it keeps working across the 49.7-day wrap. */
#ifndef SCHED_H
#define SCHED_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    uint32_t period_ms;
    uint32_t next_ms;
} sched_slot_t;

void sched_init(sched_slot_t *s, uint32_t period_ms, uint32_t phase_ms, uint32_t now_ms);
/* True at most once per period. If the caller fell more than one period
 * behind, it fires once and re-phases instead of bursting to catch up. */
bool sched_due(sched_slot_t *s, uint32_t now_ms);
/* Milliseconds until the slot is due (0 if due now). */
uint32_t sched_wait_ms(const sched_slot_t *s, uint32_t now_ms);

#endif

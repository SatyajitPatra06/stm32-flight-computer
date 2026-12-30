/* Task liveness monitor that gates the independent watchdog.
 *
 * Every task registers with a deadline and calls health_checkin() at least
 * that often (tasks block with timeouts well under their deadline, so an idle
 * task still checks in). The health task calls health_evaluate() every
 * 100 ms and refreshes the IWDG only when result.kick is true. A critical
 * task that misses its deadline stops the kicks and the IWDG resets the
 * MCU. A non-critical task that misses its deadline only sets DEGRADED. */
#ifndef HEALTH_H
#define HEALTH_H

#include <stdbool.h>
#include <stdint.h>

#define HEALTH_MAX_TASKS 8

typedef struct {
    const char *name;
    uint32_t deadline_ms;
    volatile uint32_t last_ms;
    bool critical;
    bool used;
} health_entry_t;

typedef struct {
    uint8_t ok_mask;        /* bit n: task n is fresh */
    uint8_t stale_mask;     /* registered and stale */
    bool critical_stale;
    bool kick;
} health_result_t;

void health_init(uint32_t now_ms);
/* Returns the task index (0..HEALTH_MAX_TASKS-1) or -1 when full. */
int health_register(const char *name, uint32_t deadline_ms, bool critical, uint32_t now_ms);
void health_checkin(int id, uint32_t now_ms);
health_result_t health_evaluate(uint32_t now_ms);
uint32_t health_age_ms(int id, uint32_t now_ms);
const health_entry_t *health_entry(int id);

#endif

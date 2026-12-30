#include "sched.h"

void sched_init(sched_slot_t *s, uint32_t period_ms, uint32_t phase_ms, uint32_t now_ms)
{
    s->period_ms = period_ms;
    s->next_ms = now_ms + phase_ms;
}

static bool reached(uint32_t now, uint32_t t) { return (int32_t)(now - t) >= 0; }

bool sched_due(sched_slot_t *s, uint32_t now_ms)
{
    if (!reached(now_ms, s->next_ms)) return false;
    s->next_ms += s->period_ms;
    if (reached(now_ms, s->next_ms)) s->next_ms = now_ms + s->period_ms; /* fell behind */
    return true;
}

uint32_t sched_wait_ms(const sched_slot_t *s, uint32_t now_ms)
{
    return reached(now_ms, s->next_ms) ? 0 : s->next_ms - now_ms;
}

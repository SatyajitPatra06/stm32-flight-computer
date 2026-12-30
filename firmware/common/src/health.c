#include "health.h"

#include <string.h>

static health_entry_t g_tasks[HEALTH_MAX_TASKS];

void health_init(uint32_t now_ms)
{
    (void)now_ms;
    memset(g_tasks, 0, sizeof(g_tasks));
}

int health_register(const char *name, uint32_t deadline_ms, bool critical, uint32_t now_ms)
{
    for (int i = 0; i < HEALTH_MAX_TASKS; i++) {
        if (!g_tasks[i].used) {
            g_tasks[i].name = name;
            g_tasks[i].deadline_ms = deadline_ms;
            g_tasks[i].last_ms = now_ms;
            g_tasks[i].critical = critical;
            g_tasks[i].used = true;
            return i;
        }
    }
    return -1;
}

void health_checkin(int id, uint32_t now_ms)
{
    if (id >= 0 && id < HEALTH_MAX_TASKS) g_tasks[id].last_ms = now_ms; /* one aligned 32-bit store */
}

uint32_t health_age_ms(int id, uint32_t now_ms)
{
    if (id < 0 || id >= HEALTH_MAX_TASKS || !g_tasks[id].used) return 0;
    return now_ms - g_tasks[id].last_ms; /* unsigned: correct across wrap */
}

const health_entry_t *health_entry(int id)
{
    if (id < 0 || id >= HEALTH_MAX_TASKS || !g_tasks[id].used) return 0;
    return &g_tasks[id];
}

health_result_t health_evaluate(uint32_t now_ms)
{
    health_result_t r = {0, 0, false, false};
    for (int i = 0; i < HEALTH_MAX_TASKS; i++) {
        if (!g_tasks[i].used) continue;
        if (now_ms - g_tasks[i].last_ms <= g_tasks[i].deadline_ms) {
            r.ok_mask |= (uint8_t)(1u << i);
        } else {
            r.stale_mask |= (uint8_t)(1u << i);
            if (g_tasks[i].critical) r.critical_stale = true;
        }
    }
    r.kick = !r.critical_stale;
    return r;
}

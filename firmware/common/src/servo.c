#include "servo.h"

void servo_init(servo_t *s)
{
    for (int i = 0; i < SERVO_COUNT; i++) s->us[i] = SERVO_NEUTRAL_US;
    s->last_ms = 0;
    s->active = false;
}

void servo_command(servo_t *s, const uint16_t us[SERVO_COUNT], uint32_t now_ms)
{
    for (int i = 0; i < SERVO_COUNT; i++) {
        uint16_t v = us[i];
        s->us[i] = v < SERVO_MIN_US ? SERVO_MIN_US : (v > SERVO_MAX_US ? SERVO_MAX_US : v);
    }
    s->last_ms = now_ms;
    s->active = true;
}

bool servo_outputs(servo_t *s, uint32_t now_ms, uint16_t out[SERVO_COUNT])
{
    /* Latch the timeout so it cannot un-expire when the clock wraps. */
    if (s->active && now_ms - s->last_ms > SERVO_TIMEOUT_MS) s->active = false;
    for (int i = 0; i < SERVO_COUNT; i++) out[i] = s->active ? s->us[i] : SERVO_NEUTRAL_US;
    return !s->active;
}

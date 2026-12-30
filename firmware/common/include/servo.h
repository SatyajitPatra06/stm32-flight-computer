/* Four servo pulse widths with a command timeout. */
#ifndef SERVO_H
#define SERVO_H

#include <stdbool.h>
#include <stdint.h>

#define SERVO_COUNT 4
#define SERVO_MIN_US 1000
#define SERVO_NEUTRAL_US 1500
#define SERVO_MAX_US 2000
#define SERVO_TIMEOUT_MS 500

typedef struct {
    uint16_t us[SERVO_COUNT];
    uint32_t last_ms;
    bool active;
} servo_t;

void servo_init(servo_t *s);
void servo_command(servo_t *s, const uint16_t us[SERVO_COUNT], uint32_t now_ms);
/* Writes the pulses to output. Returns true while in failsafe (neutral):
 * before the first command, and SERVO_TIMEOUT_MS after the last one. */
bool servo_outputs(servo_t *s, uint32_t now_ms, uint16_t out[SERVO_COUNT]);

#endif

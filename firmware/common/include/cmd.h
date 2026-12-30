/* Validation of FC_CMD frames. The FC application only executes a command
 * after cmd_validate() returns ACK_OK. */
#ifndef CMD_H
#define CMD_H

#include <stdbool.h>
#include <stdint.h>

#include "fc_types.h"

typedef struct {
    bool injection_enabled; /* FC_ENABLE_FAULT_INJECTION build */
    bool safe_mode;         /* in SAFE mode only PING, REBOOT, CLEAR_FAULT run */
    bool card_present;
} cmd_ctx_t;

fc_ack_t cmd_validate(uint8_t cmd, uint32_t arg, const cmd_ctx_t *ctx);

#endif

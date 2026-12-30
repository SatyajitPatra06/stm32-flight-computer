#include "cmd.h"

fc_ack_t cmd_validate(uint8_t cmd, uint32_t arg, const cmd_ctx_t *ctx)
{
    switch (cmd) {
    case CMD_PING:
    case CMD_CLEAR_FAULT:
        return ACK_OK;
    case CMD_REBOOT:
        return arg == CMD_REBOOT_MAGIC ? ACK_OK : ACK_BAD_ARG;
    case CMD_LOG_START:
        if (ctx->safe_mode) return ACK_REFUSED;
        return ctx->card_present ? ACK_OK : ACK_FAILED;
    case CMD_LOG_STOP:
    case CMD_BARO_ZERO:
        return ctx->safe_mode ? ACK_REFUSED : ACK_OK;
    case CMD_INJECT_FAULT:
        if (!ctx->injection_enabled) return ACK_REFUSED;
        if (arg < 1 || arg > INJECT_MAX) return ACK_BAD_ARG;
        return ACK_OK;
    default:
        return ACK_UNKNOWN_CMD;
    }
}

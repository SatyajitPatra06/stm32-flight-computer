/* Types shared by the firmware, the host tests and (by value) the DBC. */
#ifndef FC_TYPES_H
#define FC_TYPES_H

#include <stdint.h>

#define FW_VERSION_MAJOR 0
#define FW_VERSION_MINOR 1
#define FW_VERSION_PATCH 0

/* Values match VAL_ tables in protocol/fc_bus.dbc. */
typedef enum {
    MODE_BOOT = 0,
    MODE_NOMINAL = 1,
    MODE_DEGRADED = 2,
    MODE_SAFE = 3,
} fc_mode_t;

typedef enum {
    RESET_UNKNOWN = 0,
    RESET_POWER_ON = 1,
    RESET_PIN = 2,
    RESET_BROWNOUT = 3,
    RESET_SOFTWARE = 4,
    RESET_IWDG = 5,
    RESET_WWDG = 6,
    RESET_LOW_POWER = 7,
} reset_cause_t;

typedef enum {
    FAULT_NONE = 0,
    FAULT_HARDFAULT = 1,
    FAULT_MEMMANAGE = 2,
    FAULT_BUSFAULT = 3,
    FAULT_USAGEFAULT = 4,
    FAULT_STACK_OVERFLOW = 5,
    FAULT_MALLOC_FAILED = 6,
    FAULT_ASSERT = 7,
    FAULT_WATCHDOG = 8,
} fault_type_t;

/* FC_CMD.cmd */
typedef enum {
    CMD_PING = 1,
    CMD_LOG_START = 2,
    CMD_LOG_STOP = 3,
    CMD_REBOOT = 4,
    CMD_CLEAR_FAULT = 5,
    CMD_INJECT_FAULT = 6,
    CMD_BARO_ZERO = 7,
} fc_cmd_t;

/* FC_CMD_ACK.status */
typedef enum {
    ACK_OK = 0,
    ACK_UNKNOWN_CMD = 1,
    ACK_BAD_ARG = 2,
    ACK_BUSY = 3,
    ACK_REFUSED = 4,
    ACK_FAILED = 5,
} fc_ack_t;

/* FC_CMD.arg for CMD_INJECT_FAULT. Only honoured in builds with
 * FC_ENABLE_FAULT_INJECTION=1 (test builds, never flight builds). */
typedef enum {
    INJECT_HANG_IMU = 1,      /* critical task stops checking in -> IWDG reset */
    INJECT_HARDFAULT = 2,     /* read from an unmapped address -> BusFault */
    INJECT_STACK_OVERFLOW = 3,/* recursive call in a task -> FreeRTOS hook */
    INJECT_ASSERT = 4,        /* configASSERT(0) */
    INJECT_DIV_ZERO = 5,      /* integer divide by zero -> UsageFault */
    INJECT_HANG_LOGGER = 6,   /* non-critical task hangs -> DEGRADED, no reset */
    INJECT_MAX = 6,
} fault_inject_t;

#define CMD_REBOOT_MAGIC 0xB007B007u

#endif

/* Reset-cause decoding, the fault record that survives a reset, and the
 * boot-loop guard that drops into SAFE mode.
 *
 * persist_t lives in a .noinit RAM section: the C runtime does not zero it,
 * so a fault handler can fill it in just before NVIC_SystemReset() and the
 * next boot can read it. A CRC tells real data from power-on garbage. */
#ifndef BOOTMGR_H
#define BOOTMGR_H

#include <stdbool.h>
#include <stdint.h>

#include "fc_types.h"

#define PERSIST_MAGIC 0x46435031u /* "FCP1" */
#define SAFE_MODE_THRESHOLD 3     /* consecutive bad resets before SAFE */
#define STABLE_UPTIME_MS 60000u   /* uptime that clears the bad-reset count */

typedef struct {
    uint32_t type;          /* fault_type_t */
    uint32_t pc, lr, psr;
    uint32_t cfsr, hfsr, mmfar, bfar;
    uint32_t task_index;
    uint32_t aux;           /* assert line / overflowing task index */
    uint32_t uptime_ms;
} fault_record_t;

typedef struct {
    uint32_t magic;
    uint32_t boot_count;
    uint32_t consecutive_bad;
    uint32_t fault_valid;
    fault_record_t fault;
    uint32_t crc;
} persist_t;

typedef struct {
    reset_cause_t cause;
    fc_mode_t mode;
    uint32_t boot_count;
    bool fault_valid;
    fault_record_t fault; /* the fault from before this reset, if fault_valid */
} boot_report_t;

/* RCC_CSR flag bits on STM32F4. */
#define CSR_BORRSTF  (1u << 25)
#define CSR_PINRSTF  (1u << 26)
#define CSR_PORRSTF  (1u << 27)
#define CSR_SFTRSTF  (1u << 28)
#define CSR_IWDGRSTF (1u << 29)
#define CSR_WWDGRSTF (1u << 30)
#define CSR_LPWRRSTF (1u << 31)

reset_cause_t bootmgr_decode_csr(uint32_t csr);

bool persist_valid(const persist_t *p);
void persist_seal(persist_t *p); /* recompute CRC */

/* Record a fault. Safe to call from a fault handler: no OS calls. */
void bootmgr_record_fault(persist_t *p, const fault_record_t *f);

/* Run once per boot, before the scheduler starts. */
boot_report_t bootmgr_on_boot(persist_t *p, reset_cause_t cause);

/* Call once uptime passes STABLE_UPTIME_MS. */
void bootmgr_mark_stable(persist_t *p);

#endif

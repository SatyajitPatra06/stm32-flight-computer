#include "bootmgr.h"

#include <stddef.h>
#include <string.h>

#include "crc.h"

reset_cause_t bootmgr_decode_csr(uint32_t csr)
{
    /* Every internal reset also pulls NRST low, so PINRSTF is set alongside
     * the real cause; a power-on reset also sets BORRSTF. Check the specific
     * flags first and PIN last. */
    if (csr & CSR_LPWRRSTF) return RESET_LOW_POWER;
    if (csr & CSR_WWDGRSTF) return RESET_WWDG;
    if (csr & CSR_IWDGRSTF) return RESET_IWDG;
    if (csr & CSR_SFTRSTF) return RESET_SOFTWARE;
    if (csr & CSR_PORRSTF) return RESET_POWER_ON;
    if (csr & CSR_BORRSTF) return RESET_BROWNOUT;
    if (csr & CSR_PINRSTF) return RESET_PIN;
    return RESET_UNKNOWN;
}

static uint32_t persist_crc(const persist_t *p)
{
    return crc32(p, offsetof(persist_t, crc));
}

bool persist_valid(const persist_t *p)
{
    return p->magic == PERSIST_MAGIC && p->crc == persist_crc(p);
}

void persist_seal(persist_t *p)
{
    p->crc = persist_crc(p);
}

void bootmgr_record_fault(persist_t *p, const fault_record_t *f)
{
    if (!persist_valid(p)) {
        memset(p, 0, sizeof(*p));
        p->magic = PERSIST_MAGIC;
    }
    /* Keep the first fault: a fault inside the fault path must not hide
     * the original cause. */
    if (!p->fault_valid) {
        p->fault = *f;
        p->fault_valid = 1;
    }
    persist_seal(p);
}

boot_report_t bootmgr_on_boot(persist_t *p, reset_cause_t cause)
{
    boot_report_t r;
    memset(&r, 0, sizeof(r));
    r.cause = cause;

    if (!persist_valid(p) || cause == RESET_POWER_ON || cause == RESET_BROWNOUT) {
        /* RAM content is meaningless after power loss. */
        uint32_t keep_count = persist_valid(p) ? p->boot_count : 0;
        memset(p, 0, sizeof(*p));
        p->magic = PERSIST_MAGIC;
        p->boot_count = keep_count;
    }

    p->boot_count++;

    bool watchdog = (cause == RESET_IWDG || cause == RESET_WWDG);
    if (watchdog && !p->fault_valid) {
        /* The watchdog leaves no fault record of its own. */
        memset(&p->fault, 0, sizeof(p->fault));
        p->fault.type = FAULT_WATCHDOG;
        p->fault_valid = 1;
    }

    bool bad = watchdog || (p->fault_valid && p->fault.type != FAULT_NONE);
    if (bad)
        p->consecutive_bad++;
    else if (cause == RESET_PIN)
        p->consecutive_bad = 0; /* someone pressed reset on purpose */

    r.boot_count = p->boot_count;
    r.fault_valid = p->fault_valid != 0;
    if (r.fault_valid) r.fault = p->fault;
    r.mode = (p->consecutive_bad >= SAFE_MODE_THRESHOLD) ? MODE_SAFE : MODE_NOMINAL;

    /* Report a fault once: clear it so an unrelated reset later does not
     * report it again. The caller keeps the copy in r. */
    p->fault_valid = 0;
    memset(&p->fault, 0, sizeof(p->fault));
    persist_seal(p);
    return r;
}

void bootmgr_mark_stable(persist_t *p)
{
    if (!persist_valid(p)) return;
    p->consecutive_bad = 0;
    persist_seal(p);
}

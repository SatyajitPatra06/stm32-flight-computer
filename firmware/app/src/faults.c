/* CPU fault handlers, FreeRTOS error hooks, and deliberate faults for
 * testing. Each real fault is saved to RAM that survives a reset, then the
 * chip restarts and reports it (see bootmgr.h). */
#include "FreeRTOS.h"
#include "app.h"
#include "board.h"
#include "task.h"

persist_t g_persist __attribute__((section(".noinit")));

static void save_and_reset(fault_record_t *f)
{
    f->uptime_ms = HAL_GetTick();
    bootmgr_record_fault(&g_persist, f);
    __DSB();
    NVIC_SystemReset();
}

static uint32_t task_or_none(void)
{
    int t = xTaskGetSchedulerState() == taskSCHEDULER_NOT_STARTED ? -1 : current_task_index();
    return t < 0 ? 0xFF : (uint32_t)t;
}

/* The CPU pushed r0-r3, r12, lr, pc, psr onto the stack at `sp`. */
__attribute__((used)) void fault_from_stack(const uint32_t *sp, uint32_t type)
{
    fault_record_t f = {0};
    f.type = type;
    f.cfsr = SCB->CFSR;
    f.hfsr = SCB->HFSR;
    f.mmfar = SCB->MMFAR;
    f.bfar = SCB->BFAR;
    f.task_index = task_or_none();
    /* If saving that frame itself failed, sp may point outside RAM. */
    uint32_t a = (uint32_t)sp;
    bool stacking_failed = f.cfsr & (SCB_CFSR_MSTKERR_Msk | SCB_CFSR_STKERR_Msk);
    bool in_ram = (a >= 0x20000000u && a <= 0x20020000u - 32) || (a >= 0x10000000u && a <= 0x10010000u - 32);
    if (!stacking_failed && in_ram && (a & 3) == 0) {
        f.lr = sp[5];
        f.pc = sp[6];
        f.psr = sp[7];
    }
    save_and_reset(&f);
}

/* Naked: no compiler prologue may touch the stack before sp is read. */
#define FAULT_HANDLER(name, type) \
    __attribute__((naked)) void name(void) \
    { \
        __asm volatile("tst lr, #4      \n" \
                       "ite eq          \n" \
                       "mrseq r0, msp   \n" \
                       "mrsne r0, psp   \n" \
                       "movs r1, %0     \n" \
                       "b fault_from_stack \n" ::"i"(type)); \
    }

FAULT_HANDLER(HardFault_Handler, FAULT_HARDFAULT)
FAULT_HANDLER(MemManage_Handler, FAULT_MEMMANAGE)
FAULT_HANDLER(BusFault_Handler, FAULT_BUSFAULT)
FAULT_HANDLER(UsageFault_Handler, FAULT_USAGEFAULT)

static void software_fault(fault_type_t type, uint32_t task, uint32_t aux, uint32_t pc)
{
    fault_record_t f = {0};
    f.type = type;
    f.task_index = task;
    f.aux = aux;
    f.pc = pc;
    save_and_reset(&f);
}

void fc_assert_failed(uint32_t line)
{
    software_fault(FAULT_ASSERT, task_or_none(), line, (uint32_t)__builtin_return_address(0));
    for (;;) { }
}

void vApplicationMallocFailedHook(void) { software_fault(FAULT_MALLOC_FAILED, task_or_none(), 0, 0); }

void vApplicationStackOverflowHook(TaskHandle_t t, char *name)
{
    (void)t; (void)name;
    uint32_t i = task_or_none();
    software_fault(FAULT_STACK_OVERFLOW, i, i, 0);
}

/* ---- deliberate faults, test builds only ---- */

#if FC_ENABLE_FAULT_INJECTION
static uint32_t __attribute__((noinline)) eat_stack(uint32_t depth)
{
    volatile uint32_t pad[8];
    if (depth > 100000) return 0; /* never reached: the stack is far smaller */
    pad[0] = depth;
    vTaskDelay(1); /* FreeRTOS checks the stack at each task switch */
    return eat_stack(depth + 1) + pad[0];
}

void inject_fault(uint32_t what)
{
    volatile uint32_t zero = 0, sink;
    switch (what) {
    case INJECT_HANG_IMU: g_inject_hang = TASK_IMU + 1; break;
    case INJECT_HANG_LOGGER: g_inject_hang = TASK_LOG + 1; break;
    case INJECT_HARDFAULT: sink = *(volatile uint32_t *)0x20040000u; (void)sink; break; /* no memory there */
    case INJECT_DIV_ZERO: sink = 1u / zero; (void)sink; break;
    case INJECT_ASSERT: configASSERT(0); break;
    case INJECT_STACK_OVERFLOW: sink = eat_stack(0); (void)sink; break;
    default: break;
    }
}
#else
void inject_fault(uint32_t what) { (void)what; }
#endif

#include <string.h>

#include "FreeRTOS.h"
#include "app.h"
#include "board.h"
#include "task.h"

uint8_t ucHeap[configTOTAL_HEAP_SIZE] __attribute__((section(".ccmram"), aligned(8)));
boot_report_t g_boot;

int main(void)
{
    uint32_t csr = RCC->CSR; /* why did we reset? read before anything clears it */
    RCC->CSR |= RCC_CSR_RMVF;
    g_boot = bootmgr_on_boot(&g_persist, bootmgr_decode_csr(csr));

    SCB->SHCSR |= SCB_SHCSR_MEMFAULTENA_Msk | SCB_SHCSR_BUSFAULTENA_Msk | SCB_SHCSR_USGFAULTENA_Msk;
    SCB->CCR |= SCB_CCR_DIV_0_TRP_Msk;

    board_init();
    servo_pwm_init(); /* neutral from the first moment */
    tasks_start();
    watchdog_start();
    vTaskStartScheduler();
    configASSERT(0); /* only reached if the scheduler ran out of memory */
    return 0;
}

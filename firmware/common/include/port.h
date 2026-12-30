/* The few OS hooks the portable code needs. Host tests build with
 * FC_HOST_TEST and get no-op versions. */
#ifndef PORT_H
#define PORT_H

#if defined(FC_HOST_TEST)
#define PORT_ENTER_CRITICAL() do { } while (0)
#define PORT_EXIT_CRITICAL()  do { } while (0)
#else
#include "FreeRTOS.h"
#include "task.h"
#define PORT_ENTER_CRITICAL() taskENTER_CRITICAL()
#define PORT_EXIT_CRITICAL()  taskEXIT_CRITICAL()
#endif

/* Stops the compiler moving memory accesses across this point. */
#define PORT_COMPILER_BARRIER() __asm__ volatile("" ::: "memory")

#endif

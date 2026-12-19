/* FreeRTOSConfig.h: how the FreeRTOS kernel is built for RD-1's bench (Lab 16.1).
 *
 * Every setting is a #define the kernel reads at compile time. The ones that
 * matter most for a flight controller: preemption on, static allocation only
 * (no heap after start-up), mutexes with priority inheritance, stack checks,
 * and the two interrupt priorities that split "kernel-aware" from "untouchable"
 * interrupts (Section 16.3).
 */
#ifndef FREERTOS_CONFIG_H
#define FREERTOS_CONFIG_H
#include <stdint.h>
#include "board.h"

/* ------------------------------------------------ scheduler */
#define configCPU_CLOCK_HZ                 F_HCLK
#define configTICK_RATE_HZ                 1000      /* 1 ms tick              */
#define configUSE_PREEMPTION               1
#define configUSE_TIME_SLICING             0         /* equal priorities: no round-robin */
#define configUSE_PORT_OPTIMISED_TASK_SELECTION 1    /* CLZ instruction picks the task */
#define configMAX_PRIORITIES               8         /* 0 = idle ... 7 = most urgent */
#define configMINIMAL_STACK_SIZE           128       /* words (4 bytes each)   */
#define configMAX_TASK_NAME_LEN            10
#define configTICK_TYPE_WIDTH_IN_BITS      TICK_TYPE_WIDTH_32_BITS
#define configIDLE_SHOULD_YIELD            1
#define configUSE_TASK_NOTIFICATIONS       1
#define configTASK_NOTIFICATION_ARRAY_ENTRIES 1

/* ------------------------------------------------ memory: static only */
#define configSUPPORT_STATIC_ALLOCATION    1
#define configSUPPORT_DYNAMIC_ALLOCATION   0         /* no heap: nothing can run out later */
#define configKERNEL_PROVIDED_STATIC_MEMORY 1        /* idle task's stack from the kernel */

/* ------------------------------------------------ features */
#define configUSE_MUTEXES                  1         /* with priority inheritance */
#define configUSE_RECURSIVE_MUTEXES        0
#define configUSE_COUNTING_SEMAPHORES      0
#define configQUEUE_REGISTRY_SIZE          0
#define configUSE_TIMERS                   0
#define configUSE_CO_ROUTINES              0
#define configUSE_IDLE_HOOK                0
#define configUSE_TICK_HOOK                1         /* time-stamps each tick  */
#define configUSE_TRACE_FACILITY           1         /* task numbers, system state */
#define configGENERATE_RUN_TIME_STATS      1         /* CPU time per task      */
#define configRUN_TIME_COUNTER_TYPE        uint32_t
#define configCHECK_FOR_STACK_OVERFLOW     2         /* guard pattern at the stack end */
#define configUSE_MALLOC_FAILED_HOOK       0
#define configENABLE_BACKWARD_COMPATIBILITY 0
#define configCHECK_HANDLER_INSTALLATION   1

#define INCLUDE_vTaskDelayUntil            1
#define INCLUDE_vTaskDelay                 1
#define INCLUDE_uxTaskGetStackHighWaterMark 1
#define INCLUDE_xTaskGetCurrentTaskHandle  1
#define INCLUDE_vTaskPrioritySet           0
#define INCLUDE_vTaskSuspend               0
#define INCLUDE_vTaskDelete                0

/* ------------------------------------------------ interrupt priorities
 * The STM32F4 uses the top 4 bits of each 8-bit priority (16 levels).
 * The kernel's own interrupts (SysTick, PendSV) run at the lowest level.
 * Interrupts at 0x50 or less urgent may call "FromISR" functions; the kernel
 * masks them for a few cycles in critical sections. Interrupts more urgent
 * than 0x50 (DMA done at 0x10, for example) are never delayed by the kernel,
 * but must never call it. */
#define configPRIO_BITS                    4
#define configKERNEL_INTERRUPT_PRIORITY    0xF0
#define configMAX_SYSCALL_INTERRUPT_PRIORITY 0x50

/* ------------------------------------------------ hooks into the lab code */
void trace_switch(uint32_t task_number);
void trace_inherit(uint32_t task_number, uint32_t new_priority);
uint32_t stopwatch(void);
void assert_failed(const char *file, int line);

#define traceTASK_SWITCHED_IN()            trace_switch(pxCurrentTCB->uxTaskNumber)
#define traceTASK_PRIORITY_INHERIT(tcb, p) trace_inherit((tcb)->uxTaskNumber, (p))
#define traceTASK_PRIORITY_DISINHERIT(tcb, p) trace_inherit((tcb)->uxTaskNumber, (p))
#define portCONFIGURE_TIMER_FOR_RUN_TIME_STATS()   /* TIM5 already running */
#define portGET_RUN_TIME_COUNTER_VALUE()   stopwatch()
#define configASSERT(x) do { if (!(x)) assert_failed(__FILE__, __LINE__); } while (0)

/* The port's handlers take the names the vector table uses */
#define vPortSVCHandler     SVC_Handler
#define xPortPendSVHandler  PendSV_Handler
#define xPortSysTickHandler SysTick_Handler

#endif

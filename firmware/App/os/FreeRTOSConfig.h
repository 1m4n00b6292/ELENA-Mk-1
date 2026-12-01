/**
 * @file    FreeRTOSConfig.h
 * @brief   FreeRTOS V11.1.0 configuration for ELENA Mk1 (STM32H562, Cortex-M33, port ARM_CM33_NTZ).
 *
 * Interrupt priorities (NVIC group 4, 16 levels, lower number = more urgent):
 *   0       TIM6 HAL timebase. Never calls FreeRTOS.
 *   1..4    reserved for ISRs that must never be masked. They must not call FreeRTOS either.
 *   5..14   peripheral ISRs (SPI1 5, FDCAN 6, SPI3 7, USART1 8). May call ...FromISR() APIs.
 *   15      SysTick and PendSV (kernel).
 * The kernel masks priorities 5..15 in its critical sections (BASEPRI = 5 << 4).
 */
#ifndef FREERTOS_CONFIG_H
#define FREERTOS_CONFIG_H

#include <stdint.h>
extern uint32_t SystemCoreClock;

/* ---------------------------------------------------------------- Cortex-M33 port */
#define configENABLE_TRUSTZONE                  0   /* TZEN = 0, single (non-secure) world */
#define configRUN_FREERTOS_SECURE_ONLY          0
#define configENABLE_MPU                        0   /* CubeMX keeps one MPU region for the OTP area, privileged default map */
#define configENABLE_FPU                        1
#define configENABLE_MVE                        0
#define configCHECK_HANDLER_INSTALLATION        1   /* asserts SVC/PendSV are wired to the port */

/* ---------------------------------------------------------------- Scheduler */
#define configCPU_CLOCK_HZ                      (SystemCoreClock)
#define configTICK_RATE_HZ                      1000u
#define configUSE_PREEMPTION                    1
#define configUSE_TIME_SLICING                  1
#define configUSE_PORT_OPTIMISED_TASK_SELECTION 0   /* not available on ARMv8-M */
#define configUSE_TICKLESS_IDLE                 0
#define configMAX_PRIORITIES                    8
#define configMINIMAL_STACK_SIZE                160u   /* words */
#define configMAX_TASK_NAME_LEN                 12
#define configTICK_TYPE_WIDTH_IN_BITS           TICK_TYPE_WIDTH_32_BITS
#define configIDLE_SHOULD_YIELD                 1
#define configTASK_NOTIFICATION_ARRAY_ENTRIES   2
#define configQUEUE_REGISTRY_SIZE               8
#define configENABLE_BACKWARD_COMPATIBILITY     0
#define configUSE_NEWLIB_REENTRANT              0   /* use uart_printf(), not printf(), from tasks */

/* ---------------------------------------------------------------- Memory */
#define configSUPPORT_STATIC_ALLOCATION         0
#define configSUPPORT_DYNAMIC_ALLOCATION        1
#define configTOTAL_HEAP_SIZE                   (32u * 1024u)   /* heap_4, 640 KB SRAM total */
#define configAPPLICATION_ALLOCATED_HEAP        0

/* ---------------------------------------------------------------- Features */
#define configUSE_MUTEXES                       1
#define configUSE_RECURSIVE_MUTEXES             0
#define configUSE_COUNTING_SEMAPHORES           1
#define configUSE_QUEUE_SETS                    0
#define configUSE_TASK_NOTIFICATIONS            1
#define configUSE_STREAM_BUFFERS                1
#define configUSE_EVENT_GROUPS                  1
#define configUSE_CO_ROUTINES                   0

#define configUSE_TIMERS                        1
#define configTIMER_TASK_PRIORITY               (configMAX_PRIORITIES - 1)
#define configTIMER_QUEUE_LENGTH                8
#define configTIMER_TASK_STACK_DEPTH            256u

/* ---------------------------------------------------------------- Hooks and checks */
#define configUSE_IDLE_HOOK                     0
#define configUSE_TICK_HOOK                     0
#define configUSE_MALLOC_FAILED_HOOK            1   /* rtos_hooks.c */
#define configCHECK_FOR_STACK_OVERFLOW          2   /* rtos_hooks.c */
#define configUSE_DAEMON_TASK_STARTUP_HOOK      0

void rtos_assert_failed(const char *file, int line);
#define configASSERT(x)   do { if ((x) == 0) { rtos_assert_failed(__FILE__, __LINE__); } } while (0)

/* ---------------------------------------------------------------- Run-time stats (console `top`) */
/* TIM2 runs free at 1 MHz (started by the BSP before the scheduler). */
#define configUSE_TRACE_FACILITY                1
#define configUSE_STATS_FORMATTING_FUNCTIONS    1
#define configGENERATE_RUN_TIME_STATS           1
#define portCONFIGURE_TIMER_FOR_RUN_TIME_STATS()   do { } while (0)
#define portGET_RUN_TIME_COUNTER_VALUE()           (*(volatile uint32_t *)0x40000024u)   /* TIM2->CNT */

/* ---------------------------------------------------------------- Interrupt priorities */
#define configPRIO_BITS                         4
#define configLIBRARY_LOWEST_INTERRUPT_PRIORITY      15
#define configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY 5
#define configKERNEL_INTERRUPT_PRIORITY      (configLIBRARY_LOWEST_INTERRUPT_PRIORITY << (8 - configPRIO_BITS))
#define configMAX_SYSCALL_INTERRUPT_PRIORITY (configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY << (8 - configPRIO_BITS))

/* ---------------------------------------------------------------- API inclusion */
#define INCLUDE_vTaskPrioritySet                1
#define INCLUDE_uxTaskPriorityGet               1
#define INCLUDE_vTaskDelete                     1
#define INCLUDE_vTaskSuspend                    1
#define INCLUDE_xTaskDelayUntil                 1
#define INCLUDE_vTaskDelay                      1
#define INCLUDE_xTaskGetSchedulerState          1
#define INCLUDE_xTaskGetCurrentTaskHandle       1
#define INCLUDE_uxTaskGetStackHighWaterMark     1
#define INCLUDE_xTaskGetIdleTaskHandle          1
#define INCLUDE_eTaskGetState                   1
#define INCLUDE_xTimerPendFunctionCall          1
#define INCLUDE_xTaskAbortDelay                 1

#endif /* FREERTOS_CONFIG_H */

/**
 * @file    rtos_hooks.c
 * @brief   FreeRTOS failure hooks. All three end the same way as a CPU fault on the bench:
 *          message on the polled debug UART, LED_3 on, breakpoint if a debugger is attached,
 *          otherwise reset (CFG_FAULT_RESET 1) or stop with LED_3 blinking (0).
 */
#include "FreeRTOS.h"
#include "task.h"
#include "bsp.h"
#include "config.h"
#include "main.h"

static void rtos_die(void) __attribute__((noreturn));

static void rtos_die(void)
{
    dbg_flush();
    led_set(LED_FAULT, true);
#if CFG_FAULT_RESET
    NVIC_SystemReset();
#endif
    if (CoreDebug->DHCSR & CoreDebug_DHCSR_C_DEBUGEN_Msk) {
        __BKPT(1);
    }
    for (;;) {
        led_toggle(LED_FAULT);
        for (volatile uint32_t i = 0; i < 4000000u; i++) { }
    }
}

void rtos_assert_failed(const char *file, int line)
{
    __disable_irq();
    dbg_printf("\n*** RTOS assert: %s:%d ***\n", file, line);
    rtos_die();
}

void vApplicationStackOverflowHook(TaskHandle_t task, char *name)
{
    (void)task;
    __disable_irq();
    dbg_printf("\n*** Stack overflow in task '%s' ***\n", name);
    rtos_die();
}

void vApplicationMallocFailedHook(void)
{
    __disable_irq();
    dbg_printf("\n*** FreeRTOS heap exhausted (%u bytes total) ***\n", (unsigned)configTOTAL_HEAP_SIZE);
    rtos_die();
}

/**
 * @file    bsp.c
 * @brief   L1 BSP bring-up and boot banner.
 */
#include "bsp.h"
#include "config.h"
#include "main.h"

#define HEARTBEAT_HALF_PERIOD_MS   500u

void bsp_init(void)
{
    reset_init();          /* first: must read RCC->RSR before anything clears it */
    fault_init();
    leds_init();
    time_init();

    dbg_printf("\nELENA Mk1 FW %s (built %s %s)\n", FW_VERSION_STR, __DATE__, __TIME__);
    dbg_printf("SYSCLK %lu MHz, reset cause: %s\n",
               (unsigned long)(HAL_RCC_GetSysClockFreq() / 1000000u), reset_cause_str(reset_cause()));
    dbg_printf("IWDG %s (%u ms), host watchdog %s\n",
               CFG_IWDG_ENABLE ? "on" : "OFF", (unsigned)CFG_IWDG_TIMEOUT_MS,
               CFG_HOST_WDT_ENABLE ? "on" : "OFF");
    fault_print_last();

    leds_chase(100u);      /* visual check of all four LEDs, 400 ms */
}

void bsp_poll(void)
{
    static uint32_t last_ms;
    const uint32_t now = time_ms();

    wdt_kick();
    if ((uint32_t)(now - last_ms) >= HEARTBEAT_HALF_PERIOD_MS) {
        last_ms = now;
        led_toggle(LED_HEARTBEAT);
    }

    bsp_test_fault_check();
}

void bsp_test_fault_check(void)
{
#if CFG_TEST_FAULT
    if (time_ms() > 5000u) {
        dbg_puts("CFG_TEST_FAULT: reading an unmapped address now\n");
        (void)*(volatile uint32_t *)0x0FF00000u;   /* reserved region -> BusFault */
    }
#endif
#if CFG_TEST_IWDG && CFG_IWDG_ENABLE
    if (time_ms() > 5000u) {
        dbg_puts("CFG_TEST_IWDG: hanging with interrupts off, expect an IWDG reset\n");
        dbg_flush();
        __disable_irq();
        for (;;) { }                                 /* nobody kicks the IWDG any more */
    }
#endif
}

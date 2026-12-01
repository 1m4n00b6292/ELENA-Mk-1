/**
 * @file    app_main.c
 * @brief   Task setup. At L4 there are five tasks:
 *            link   (prio 6) SPI1 slave link to the Pi: validates each frame, answers, re-arms DMA, DRDY
 *            imu    (prio 4) polls the ICM-42688 at 1 kHz and publishes the latest sample
 *            canrx  (prio 3) hands every received CAN frame to the unidrive driver
 *            boot   (prio 2) starts the bus drivers, runs the self-test, then the bring-up shell
 *            hb     (prio 1) heartbeat LED_1 at 1 Hz and the IWDG kick (every 20 ms)
 *          L5 adds the control task.
 */
#include "app_main.h"
#include "FreeRTOS.h"
#include "task.h"
#include "bsp.h"
#include "config.h"
#include "can_bus.h"
#include "spi_bus.h"
#include "uart_dma.h"
#include "selftest.h"
#include "bringup_shell.h"
#include "unidrive.h"
#include "can_rx_task.h"
#include "imu_task.h"
#include "status_led.h"
#include "params.h"
#include "spi_link.h"
#include "link_app.h"

#define PRIO_HB     (tskIDLE_PRIORITY + 1)
#define PRIO_BOOT   (tskIDLE_PRIORITY + 2)

static void hb_task(void *arg)
{
    (void)arg;
    TickType_t last = xTaskGetTickCount();
    unsigned n = 0;
    for (;;) {
        vTaskDelayUntil(&last, pdMS_TO_TICKS(20));
        wdt_kick();
        bsp_test_fault_check();    /* no-op unless CFG_TEST_FAULT is 1 */
#if CFG_LED_UART_RX
        /* LED_2 lights for 100 ms after any byte arrives on USART1. LED_2 is the ARMED LED from L5 on;
         * until then it is free, so it shows console RX activity. */
        uint32_t ago;
        led_set(LED_ARMED, uart_rx_activity(&ago) && ago < 100u);       /* bytes received by USART1 */
#endif
        status_led_tick(20);       /* LED_3 blink codes, see status_led.h */
        if (++n >= 25u) {          /* 25 x 20 ms = 500 ms half period */
            n = 0;
            led_toggle(LED_HEARTBEAT);
        }
    }
}

static void boot_task(void *arg)
{
    (void)arg;
    uart_dma_init();
    params_init();                     /* L4: before anything reads a parameter */
#if CFG_LED_UART_RX
    uart_rx_pin_diag_init();
#endif
    spi_bus_init();
    if (!can_bus_start(CAN_MODE_NORMAL)) {
        uart_puts("CAN: FDCAN1 failed to start\n");
    }
    uart_printf("FreeRTOS %s running, heap free %u bytes\n",
                tskKERNEL_VERSION_NUMBER, (unsigned)xPortGetFreeHeapSize());

    const uint32_t fails = selftest_run();
    status_led_set_selftest(fails);    /* LED_3 blink code 4-1 if an internal check failed */

    /* L3: start after the self-test, which uses CAN loopback and reads its own frames. */
    unidrive_init();
    canrx_task_start();
    imu_task_start();                  /* inits the IMU itself, retries every second if it is missing */

    /* L4: SPI1 slave link to the Pi (LED_4 / D3 toggles every 10 valid frames). */
    spi_link_start(&link_app);

    bringup_shell_run();               /* never returns */
}

void app_main(void)
{
    BaseType_t ok = pdPASS;
    ok &= xTaskCreate(hb_task,   "hb",   256,  NULL, PRIO_HB,   NULL);
    ok &= xTaskCreate(boot_task, "boot", 1024, NULL, PRIO_BOOT, NULL);
    configASSERT(ok == pdPASS);

    vTaskStartScheduler();
    for (;;) { }                       /* only reached if the idle task could not be created */
}

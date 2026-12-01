/**
 * @file    app_main.c
 * @brief   Task setup. At L5 there are six tasks:
 *            link   (prio 6) SPI1 slave link to the Pi: validates each frame, answers, re-arms DMA, DRDY
 *            ctrl   (prio 5) L5 control: state machine, kinematics, fault manager, SPEED_CMD at 100 Hz
 *            imu    (prio 4) polls the ICM-42688 at 1 kHz and publishes the latest sample
 *            canrx  (prio 3) hands every received CAN frame to the unidrive driver
 *            boot   (prio 2) starts the bus drivers, runs the self-test, then the bring-up shell
 *            hb     (prio 1) heartbeat LED_1 at 1 Hz and the IWDG kick (every 20 ms)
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
#include "control_task.h"

#define PRIO_HB     (tskIDLE_PRIORITY + 1)
#define PRIO_BOOT   (tskIDLE_PRIORITY + 2)

static void hb_task(void *arg)
{
    (void)arg;
    TickType_t last = xTaskGetTickCount();
    unsigned n = 0;
    for (;;) {
        vTaskDelayUntil(&last, pdMS_TO_TICKS(20));
        /* IWDG: kick only while the control task is alive (it steps every 10 ms). If it stalls, the
         * watchdog resets the MCU and the drivers stop on their own command timeout. */
        static uint32_t last_alive;
        const uint32_t a = control_alive();
        if (!control_running() || a != last_alive) { wdt_kick(); }
        last_alive = a;
        bsp_test_fault_check();    /* no-op unless CFG_TEST_FAULT is 1 */
        /* LED_2 is the ARMED LED (steady on). While disarmed it flashes on console RX bytes (CFG_LED_UART_RX). */
        bool led2 = control_is_armed();
#if CFG_LED_UART_RX
        uint32_t ago;
        led2 = led2 || (uart_rx_activity(&ago) && ago < 100u);
#endif
        led_set(LED_ARMED, led2);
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

    /* L5: control task, 100 Hz SPEED_CMD to the drivers. Before the link so the first telemetry is real. */
    control_start();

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

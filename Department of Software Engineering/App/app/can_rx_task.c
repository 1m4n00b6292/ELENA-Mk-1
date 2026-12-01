/**
 * @file    can_rx_task.c
 * @brief   CAN receive dispatch, see can_rx_task.h.
 */
#include "can_rx_task.h"
#include "FreeRTOS.h"
#include "task.h"
#include "can_bus.h"
#include "unidrive.h"
#include "uart_dma.h"

#define PRIO_CANRX    (tskIDLE_PRIORITY + 3)
#define STACK_CANRX   512u     /* uart_printf needs about 450 bytes */

static TaskHandle_t   task;
static volatile bool  monitor;
static volatile bool  paused;
static volatile uint32_t unknown;

static void print_frame(const can_frame_t *f)
{
    char hex[3 * 8 + 1];
    static const char digits[] = "0123456789ABCDEF";
    unsigned k = 0;
    for (unsigned i = 0; i < f->dlc && i < 8u; i++) {
        hex[k++] = ' ';
        hex[k++] = digits[f->data[i] >> 4];
        hex[k++] = digits[f->data[i] & 0x0Fu];
    }
    hex[k] = '\0';
    uart_printf("%10lu us  ID 0x%03X  FIFO%u  DLC %u :%s\n", (unsigned long)f->t_us, f->id, f->fifo, f->dlc, hex);
}

static void canrx_task(void *arg)
{
    (void)arg;
    can_frame_t f;
    for (;;) {
        if (paused) {
            vTaskDelay(pdMS_TO_TICKS(5));
            continue;
        }
        if (!can_bus_receive(&f, pdMS_TO_TICKS(20))) { continue; }
        if (!unidrive_on_frame(&f)) { unknown++; }
        if (monitor) { print_frame(&f); }
    }
}

void canrx_task_start(void)
{
    BaseType_t ok = xTaskCreate(canrx_task, "canrx", STACK_CANRX, NULL, PRIO_CANRX, &task);
    configASSERT(ok == pdPASS);
}

void canrx_set_monitor(bool on) { monitor = on; }
bool canrx_monitor(void)        { return monitor; }
uint32_t canrx_unknown_frames(void) { return unknown; }

void canrx_pause(bool pause)
{
    paused = pause;
    if (pause) { vTaskDelay(pdMS_TO_TICKS(25)); }   /* let a receive in progress finish */
}

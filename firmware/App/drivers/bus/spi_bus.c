/**
 * @file    spi_bus.c
 * @brief   SPI3 master driver, see spi_bus.h.
 */
#include "spi_bus.h"
#include <string.h>
#include "semphr.h"
#include "task.h"
#include "main.h"

extern SPI_HandleTypeDef hspi3;

typedef struct {
    GPIO_TypeDef *port;
    uint16_t      pin;
} cs_pin_t;

static const cs_pin_t cs_pins[SPI_DEV_COUNT] = {
    [SPI_DEV_IMU] = { SPI3_CS1_GPIO_Port, SPI3_CS1_Pin },
    [SPI_DEV_CS2] = { SPI3_CS2_GPIO_Port, SPI3_CS2_Pin },
    [SPI_DEV_CS3] = { SPI3_CS3_GPIO_Port, SPI3_CS3_Pin },
};

static SemaphoreHandle_t     bus_mutex;
static TaskHandle_t volatile waiter;
static volatile bool         xfer_error;
static uint8_t               tx_buf[SPI_BUS_MAX_XFER];   /* DMA reads/writes only these two */
static uint8_t               rx_buf[SPI_BUS_MAX_XFER];
static spi_stats_t           stats;

/* Callers have already checked d < SPI_DEV_COUNT. */
static inline void cs_low(spi_dev_t d)  { cs_pins[d].port->BSRR = (uint32_t)cs_pins[d].pin << 16; }
static inline void cs_high(spi_dev_t d) { cs_pins[d].port->BSRR = cs_pins[d].pin; }

void spi_bus_init(void)
{
    if (bus_mutex == NULL) {
        bus_mutex = xSemaphoreCreateMutex();
        configASSERT(bus_mutex);
    }
    for (unsigned d = 0; d < SPI_DEV_COUNT; d++) {
        cs_high((spi_dev_t)d);
    }
}

/* tx_buf/rx_buf hold the transfer. Caller owns the bus. */
static spi_status_t run(spi_dev_t dev, size_t len, TickType_t timeout)
{
    const bool rtos = xTaskGetSchedulerState() == taskSCHEDULER_RUNNING;
    spi_status_t st = SPI_OK;

    cs_low(dev);
    if (!rtos) {
        if (HAL_SPI_TransmitReceive(&hspi3, tx_buf, rx_buf, (uint16_t)len, 10u) != HAL_OK) {
            st = SPI_ERR_HAL;
        }
    } else {
        xfer_error = false;
        waiter = xTaskGetCurrentTaskHandle();
        (void)ulTaskNotifyTakeIndexed(1, pdTRUE, 0);          /* drop a stale notification */
        if (HAL_SPI_TransmitReceive_DMA(&hspi3, tx_buf, rx_buf, (uint16_t)len) != HAL_OK) {
            st = SPI_ERR_HAL;
        } else if (ulTaskNotifyTakeIndexed(1, pdTRUE, timeout) == 0u) {
            (void)HAL_SPI_Abort(&hspi3);
            st = SPI_ERR_TIMEOUT;
        } else if (xfer_error) {
            st = SPI_ERR_HAL;
        }
        waiter = NULL;
    }
    cs_high(dev);

    stats.xfers++;
    if (st == SPI_ERR_TIMEOUT) { stats.timeouts++; }
    else if (st != SPI_OK)     { stats.errors++; }
    return st;
}

static bool lock(TickType_t timeout)
{
    if (xTaskGetSchedulerState() != taskSCHEDULER_RUNNING) {
        return true;
    }
    return xSemaphoreTake(bus_mutex, timeout) == pdTRUE;
}

static void unlock(void)
{
    if (xTaskGetSchedulerState() == taskSCHEDULER_RUNNING) {
        xSemaphoreGive(bus_mutex);
    }
}

spi_status_t spi_bus_xfer(spi_dev_t dev, const uint8_t *tx, uint8_t *rx, size_t len, TickType_t timeout)
{
    if (dev >= SPI_DEV_COUNT || len == 0u || len > SPI_BUS_MAX_XFER) {
        return SPI_ERR_ARG;
    }
    if (!lock(timeout)) {
        return SPI_ERR_BUSY;
    }
    if (tx) { memcpy(tx_buf, tx, len); } else { memset(tx_buf, 0, len); }
    const spi_status_t st = run(dev, len, timeout);
    if (rx && st == SPI_OK) { memcpy(rx, rx_buf, len); }
    unlock();
    return st;
}

spi_status_t spi_bus_read(spi_dev_t dev, uint8_t cmd, uint8_t *rx, size_t len, TickType_t timeout)
{
    if (dev >= SPI_DEV_COUNT || rx == NULL || len == 0u || len + 1u > SPI_BUS_MAX_XFER) {
        return SPI_ERR_ARG;
    }
    if (!lock(timeout)) {
        return SPI_ERR_BUSY;
    }
    memset(tx_buf, 0, len + 1u);
    tx_buf[0] = cmd;
    const spi_status_t st = run(dev, len + 1u, timeout);
    if (st == SPI_OK) { memcpy(rx, &rx_buf[1], len); }
    unlock();
    return st;
}

spi_status_t spi_bus_write(spi_dev_t dev, uint8_t cmd, const uint8_t *tx, size_t len, TickType_t timeout)
{
    if (dev >= SPI_DEV_COUNT || (tx == NULL && len) || len + 1u > SPI_BUS_MAX_XFER) {
        return SPI_ERR_ARG;
    }
    if (!lock(timeout)) {
        return SPI_ERR_BUSY;
    }
    tx_buf[0] = cmd;
    if (len) { memcpy(&tx_buf[1], tx, len); }
    const spi_status_t st = run(dev, len + 1u, timeout);
    unlock();
    return st;
}

void spi_bus_get_stats(spi_stats_t *out)
{
    taskENTER_CRITICAL();
    *out = stats;
    taskEXIT_CRITICAL();
}

void spi_bus_on_done(bool error)
{
    BaseType_t woken = pdFALSE;
    xfer_error = error;
    if (waiter) {
        vTaskNotifyGiveIndexedFromISR(waiter, 1, &woken);
    }
    portYIELD_FROM_ISR(woken);
}

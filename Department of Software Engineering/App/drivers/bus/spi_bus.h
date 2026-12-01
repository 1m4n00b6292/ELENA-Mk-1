/**
 * @file    spi_bus.h
 * @brief   L2: SPI3 master on the external header (PC10 SCK, PC11 MISO, PC12 MOSI), mode 0, 6 MHz.
 *          Three software chip selects, idle high: CS1 PD2 (ICM-42688 IMU), CS2 PB3, CS3 PB4.
 *          One transfer at a time (mutex). Transfers use GPDMA and block the calling task until done;
 *          before the scheduler starts they run polled.
 */
#ifndef ELENA_SPI_BUS_H
#define ELENA_SPI_BUS_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "FreeRTOS.h"

typedef enum {
    SPI_DEV_IMU = 0,   /**< CS1, PD2 */
    SPI_DEV_CS2,       /**< CS2, PB3, spare */
    SPI_DEV_CS3,       /**< CS3, PB4, spare */
    SPI_DEV_COUNT
} spi_dev_t;

typedef enum {
    SPI_OK = 0,
    SPI_ERR_ARG,
    SPI_ERR_BUSY,      /**< mutex not obtained within the timeout */
    SPI_ERR_TIMEOUT,   /**< DMA did not finish; transfer aborted */
    SPI_ERR_HAL,
} spi_status_t;

#define SPI_BUS_MAX_XFER   64u   /**< bytes per transfer, command byte included */

typedef struct {
    uint32_t xfers;
    uint32_t errors;
    uint32_t timeouts;
} spi_stats_t;

void         spi_bus_init(void);

/** Full-duplex transfer of @p len bytes with CS held low. @p tx NULL sends zeros, @p rx NULL discards. */
spi_status_t spi_bus_xfer(spi_dev_t dev, const uint8_t *tx, uint8_t *rx, size_t len, TickType_t timeout);

/** Send one command byte, then read @p len bytes (CS held low throughout).
 *  For the ICM-42688 a register read is cmd = reg | 0x80. */
spi_status_t spi_bus_read(spi_dev_t dev, uint8_t cmd, uint8_t *rx, size_t len, TickType_t timeout);
/** Send one command byte followed by @p len data bytes. */
spi_status_t spi_bus_write(spi_dev_t dev, uint8_t cmd, const uint8_t *tx, size_t len, TickType_t timeout);

void         spi_bus_get_stats(spi_stats_t *out);

/* Called from hal_callbacks.c only. */
void         spi_bus_on_done(bool error);

#endif /* ELENA_SPI_BUS_H */

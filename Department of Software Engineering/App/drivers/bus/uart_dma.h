/**
 * @file    uart_dma.h
 * @brief   L2: USART1 (PB14 TX / PB15 RX, 115200 8N1) with GPDMA in both directions.
 *          TX: 1 KB ring buffer, drained by DMA in contiguous chunks, refilled from the TX-complete ISR.
 *          RX: receive-to-idle DMA into a 64-byte buffer, copied into a 256-byte stream buffer.
 *              Line errors (framing, noise) are counted but never stop reception, and uart_read()
 *              restarts the receiver if it is ever found stopped, so a glitch on RX cannot kill input.
 *          Thread-safe for any number of writer tasks and one reader task.
 *          Before the scheduler starts, and in fault handlers, use the polled dbg_* functions (bsp_dbg.h).
 */
#ifndef ELENA_UART_DMA_H
#define ELENA_UART_DMA_H

#include <stddef.h>
#include <stdbool.h>
#include <stdint.h>
#include "FreeRTOS.h"

#define UART_TX_RING_SIZE    1024u
#define UART_RX_DMA_SIZE     64u
#define UART_RX_STREAM_SIZE  256u

typedef struct {
    uint32_t tx_bytes;
    uint32_t tx_dropped;     /**< bytes lost because the ring stayed full past the timeout */
    uint32_t rx_bytes;
    uint32_t rx_dropped;     /**< bytes lost because nobody read the stream buffer */
    uint32_t tx_restarts;    /**< TX found stuck (data pending, no progress) and restarted */
    uint32_t rx_errors;      /**< overrun, framing, noise (each one is counted, reception keeps going) */
    uint32_t rx_restarts;    /**< times the RX watchdog found the receiver stopped and restarted it */
    uint32_t rx_arm_fails;   /**< HAL refused to start a reception (retried by the watchdog) */
} uart_stats_t;

/** Create the RTOS objects and start reception. Call once from a task, or before the scheduler starts. */
void   uart_dma_init(void);

/** Queue bytes for transmission. Blocks up to @p timeout while the ring is full.
 *  @return bytes accepted (less than @p len only on timeout). */
size_t uart_write(const void *data, size_t len, TickType_t timeout);
/** Like uart_write but "\n" becomes "\r\n". */
void   uart_puts(const char *s);
/** printf to the UART, "\n" becomes "\r\n". Output longer than 192 characters is cut. */
void   uart_printf(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
/** Block until everything queued has left the pin, or @p timeout. */
void   uart_flush(TickType_t timeout);

/** Read up to @p max received bytes. Waits up to @p timeout for the first byte.
 *  Also runs the RX watchdog, so the reader task must call it regularly (it does so at least every 20 ms
 *  while it waits). */
size_t uart_read(void *buf, size_t max, TickType_t timeout);

void   uart_get_stats(uart_stats_t *out);

/* Called from hal_callbacks.c only. */
void   uart_dma_on_tx_cplt(void);
void   uart_dma_on_rx_event(uint16_t size);
void   uart_dma_on_error(void);

/** Time since the last received byte (for an activity LED). @return false if nothing was ever received. */
bool uart_rx_activity(uint32_t *ms_ago);

/* RX diagnostics (bench). uart_rx_pin_diag_init() watches PB15 itself for falling edges (EXTI15).
 * uart_rx_pin_activity(): time since the last edge on the pin, call every few ms (it re-arms the EXTI).
 * uart_rx_receiver_ok(): USART enabled, receiver on, RX DMA running. */
void     uart_rx_pin_diag_init(void);
bool     uart_rx_pin_activity(uint32_t *ms_ago);
uint32_t uart_rx_pin_edges(void);
bool     uart_rx_receiver_ok(void);

#endif /* ELENA_UART_DMA_H */

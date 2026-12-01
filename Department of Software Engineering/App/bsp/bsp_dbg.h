/**
 * @file    bsp_dbg.h
 * @brief   L1 BSP: blocking (polled) text output on USART1, 115200.
 *          Used for the boot banner and the fault dump, where nothing else can be trusted.
 *          printf() also lands here until the DMA UART driver (L2, phase 3) takes over.
 *          Not thread-safe: once FreeRTOS runs, use the logger instead.
 */
#ifndef ELENA_BSP_DBG_H
#define ELENA_BSP_DBG_H

#include <stdint.h>

void dbg_putc(char c);
void dbg_puts(const char *s);                        /**< "\n" is sent as "\r\n" */
void dbg_hex32(uint32_t v);                          /**< "0x1234ABCD", no allocation */
void dbg_printf(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
void dbg_flush(void);                                /**< Wait until the last bit left the pin */

#endif /* ELENA_BSP_DBG_H */

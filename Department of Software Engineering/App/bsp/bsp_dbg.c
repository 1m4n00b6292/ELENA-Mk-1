/**
 * @file    bsp_dbg.c
 * @brief   Polled USART1 writes straight to TDR. Works with interrupts off and inside
 *          fault handlers, as long as MX_USART1_UART_Init() has run.
 */
#include "bsp_dbg.h"
#include <stdarg.h>
#include <stdio.h>
#include "stm32h5xx.h"

#define DBG_UART            USART1
#define DBG_SPIN_LIMIT      200000u    /* ~1 ms at 168 MHz; never hang if the UART is off */

void dbg_putc(char c)
{
    uint32_t spin = DBG_SPIN_LIMIT;
    while (((DBG_UART->ISR & USART_ISR_TXE_TXFNF) == 0u) && (--spin != 0u)) { }
    DBG_UART->TDR = (uint8_t)c;
}

void dbg_puts(const char *s)
{
    while (*s != '\0') {
        if (*s == '\n') { dbg_putc('\r'); }
        dbg_putc(*s++);
    }
}

void dbg_hex32(uint32_t v)
{
    static const char hex[] = "0123456789ABCDEF";
    dbg_putc('0');
    dbg_putc('x');
    for (int shift = 28; shift >= 0; shift -= 4) {
        dbg_putc(hex[(v >> shift) & 0xFu]);
    }
}

void dbg_printf(const char *fmt, ...)
{
    char buf[160];
    va_list ap;
    va_start(ap, fmt);
    (void)vsnprintf(buf, sizeof buf, fmt, ap);
    va_end(ap);
    dbg_puts(buf);
}

void dbg_flush(void)
{
    uint32_t spin = DBG_SPIN_LIMIT * 4u;
    while (((DBG_UART->ISR & USART_ISR_TC) == 0u) && (--spin != 0u)) { }
}

/* printf() -> _write() (syscalls.c) -> __io_putchar() */
int __io_putchar(int ch)
{
    if (ch == '\n') { dbg_putc('\r'); }
    dbg_putc((char)ch);
    return ch;
}

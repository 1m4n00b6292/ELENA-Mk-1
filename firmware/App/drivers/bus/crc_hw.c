/**
 * @file    crc_hw.c
 * @brief   CRC-16/CCITT-FALSE on the CRC peripheral, configured by CubeMX (MX_CRC_Init):
 *          16-bit polynomial 0x1021, init 0xFFFF (the low half of the default 0xFFFFFFFF), byte input,
 *          no reflection. Registers are written directly: the HAL call costs more than the CRC itself.
 */
#include "crc.h"
#include "FreeRTOS.h"
#include "task.h"
#include "stm32h5xx.h"

uint16_t crc16_ccitt(const void *data, size_t len)
{
    const uint8_t *p = (const uint8_t *)data;
    volatile uint8_t *dr8 = (volatile uint8_t *)&CRC->DR;

    /* One peripheral, callers in several tasks and ISRs: mask kernel-aware interrupts.
     * 62 bytes take about 0.5 us at 168 MHz. */
    const UBaseType_t saved = taskENTER_CRITICAL_FROM_ISR();
    CRC->CR |= CRC_CR_RESET;
    while (len--) {
        *dr8 = *p++;
    }
    const uint16_t crc = (uint16_t)(CRC->DR & 0xFFFFu);
    taskEXIT_CRITICAL_FROM_ISR(saved);
    return crc;
}

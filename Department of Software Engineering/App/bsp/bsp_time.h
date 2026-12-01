/**
 * @file    bsp_time.h
 * @brief   L1 BSP: microsecond clock from TIM2 (168 MHz / 168 = 1 MHz, 32-bit, free running).
 *          Wraps every 2^32 us = 71.6 min; always subtract timestamps as uint32_t.
 */
#ifndef ELENA_BSP_TIME_H
#define ELENA_BSP_TIME_H

#include <stdint.h>
#include "stm32h5xx.h"

void time_init(void);                          /**< Starts TIM2 */

static inline uint32_t time_us(void)           /**< ISR-safe, ~2 cycles */
{
    return TIM2->CNT;
}

static inline uint32_t time_since_us(uint32_t t0)
{
    return (uint32_t)(time_us() - t0);         /* correct across one wrap */
}

void     delay_us(uint32_t us);                /**< Busy wait, for short device timings only */
uint32_t time_ms(void);                        /**< HAL tick (TIM6), milliseconds since boot */

#endif /* ELENA_BSP_TIME_H */

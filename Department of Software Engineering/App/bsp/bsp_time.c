/**
 * @file    bsp_time.c
 * @brief   TIM2 is configured by CubeMX (PSC 167, ARR 0xFFFFFFFF); this only starts it.
 */
#include "bsp_time.h"
#include "main.h"

extern TIM_HandleTypeDef htim2;   /* defined by CubeMX in main.c */

void time_init(void)
{
    TIM2->CNT = 0u;
    (void)HAL_TIM_Base_Start(&htim2);
}

void delay_us(uint32_t us)
{
    const uint32_t t0 = time_us();
    while (time_since_us(t0) < us) { }
}

uint32_t time_ms(void)
{
    return HAL_GetTick();
}

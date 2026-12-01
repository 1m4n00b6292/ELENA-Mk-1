/**
 * @file    bsp_leds.c
 * @brief   Status LEDs on PC0..PC3. Pin names come from CubeMX (main.h).
 */
#include "bsp_leds.h"
#include "main.h"

typedef struct {
    GPIO_TypeDef *port;
    uint16_t      pin;
} led_pin_t;

static const led_pin_t s_led[LED_COUNT] = {
    [LED_HEARTBEAT] = { LED_1_GPIO_Port, LED_1_Pin },
    [LED_ARMED]     = { LED_2_GPIO_Port, LED_2_Pin },
    [LED_FAULT]     = { LED_3_GPIO_Port, LED_3_Pin },
    [LED_LINK]      = { LED_4_GPIO_Port, LED_4_Pin },
};

void leds_init(void)
{
    leds_all(false);
}

void led_set(led_id_t led, bool on)
{
    if (led >= LED_COUNT) { return; }
    /* BSRR: low half sets, high half resets. One store, so no read-modify-write race. */
    s_led[led].port->BSRR = on ? (uint32_t)s_led[led].pin : ((uint32_t)s_led[led].pin << 16);
}

void led_toggle(led_id_t led)
{
    if (led >= LED_COUNT) { return; }
    const bool is_on = (s_led[led].port->ODR & s_led[led].pin) != 0u;
    led_set(led, !is_on);
}

void leds_all(bool on)
{
    for (unsigned i = 0; i < LED_COUNT; i++) {
        led_set((led_id_t)i, on);
    }
}

void leds_chase(unsigned step_ms)
{
    for (unsigned i = 0; i < LED_COUNT; i++) {
        led_set((led_id_t)i, true);
        HAL_Delay(step_ms);
        led_set((led_id_t)i, false);
    }
}

/**
 * @file    bsp_leds.h
 * @brief   L1 BSP: the four status LEDs (active high), named by their role in the frame spec.
 *          All calls are ISR-safe (single BSRR write).
 */
#ifndef ELENA_BSP_LEDS_H
#define ELENA_BSP_LEDS_H

#include <stdbool.h>

typedef enum {
    LED_HEARTBEAT = 0,  /**< LED_1, PC3: 1 Hz blink while running */
    LED_ARMED,          /**< LED_2, PC2: motors armed */
    LED_FAULT,          /**< LED_3, PC1: FAULT or ESTOP */
    LED_LINK,           /**< LED_4, PC0: SPI link alive */
    LED_COUNT
} led_id_t;

void leds_init(void);                 /**< All off */
void led_set(led_id_t led, bool on);
void led_toggle(led_id_t led);
void leds_all(bool on);
void leds_chase(unsigned step_ms);    /**< Boot self-test: each LED on in turn (blocking) */

#endif /* ELENA_BSP_LEDS_H */

/**
 * @file    bsp_reset.h
 * @brief   L1 BSP: why did the MCU last reset? Latched once at boot, then cleared in RCC.
 */
#ifndef ELENA_BSP_RESET_H
#define ELENA_BSP_RESET_H

typedef enum {
    RESET_POWER_ON = 0,   /**< Power-on or brown-out */
    RESET_PIN,            /**< NRST pin (button, debugger) */
    RESET_SOFTWARE,       /**< NVIC_SystemReset() */
    RESET_IWDG,           /**< Independent watchdog */
    RESET_WWDG,           /**< Window watchdog */
    RESET_LOW_POWER,      /**< Illegal Stop/Standby entry */
    RESET_UNKNOWN
} reset_cause_t;

/** Read RCC->RSR, remember the cause, clear the flags. Call first in bsp_init(). */
void          reset_init(void);
reset_cause_t reset_cause(void);
const char   *reset_cause_str(reset_cause_t cause);

#endif /* ELENA_BSP_RESET_H */

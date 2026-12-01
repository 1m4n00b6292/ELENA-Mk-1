/**
 * @file    bsp_reset.c
 * @brief   Reset cause from RCC_RSR. Several flags can be set together
 *          (a power-on also sets PINRSTF), so the most specific one wins.
 */
#include "bsp_reset.h"
#include "stm32h5xx.h"

static reset_cause_t s_cause = RESET_UNKNOWN;

void reset_init(void)
{
    const uint32_t rsr = RCC->RSR;

    if      (rsr & RCC_RSR_IWDGRSTF) { s_cause = RESET_IWDG; }
    else if (rsr & RCC_RSR_WWDGRSTF) { s_cause = RESET_WWDG; }
    else if (rsr & RCC_RSR_SFTRSTF)  { s_cause = RESET_SOFTWARE; }
    else if (rsr & RCC_RSR_LPWRRSTF) { s_cause = RESET_LOW_POWER; }
    else if (rsr & RCC_RSR_BORRSTF)  { s_cause = RESET_POWER_ON; }
    else if (rsr & RCC_RSR_PINRSTF)  { s_cause = RESET_PIN; }
    else                             { s_cause = RESET_UNKNOWN; }

    RCC->RSR |= RCC_RSR_RMVF;   /* clear so the next reset reads fresh flags */
}

reset_cause_t reset_cause(void)
{
    return s_cause;
}

const char *reset_cause_str(reset_cause_t cause)
{
    switch (cause) {
    case RESET_POWER_ON:  return "power-on";
    case RESET_PIN:       return "NRST pin";
    case RESET_SOFTWARE:  return "software";
    case RESET_IWDG:      return "IWDG";
    case RESET_WWDG:      return "WWDG";
    case RESET_LOW_POWER: return "low-power";
    default:              return "unknown";
    }
}

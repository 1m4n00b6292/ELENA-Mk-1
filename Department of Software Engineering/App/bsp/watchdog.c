/**
 * @file    watchdog.c
 * @brief   IWDG driven directly through registers, so CubeMX does not start it
 *          and the build switch in config.h has full control.
 */
#include "watchdog.h"
#include "config.h"
#include "bsp_reset.h"
#include "stm32h5xx.h"

#define IWDG_KEY_RELOAD   0xAAAAu
#define IWDG_KEY_ENABLE   0xCCCCu
#define IWDG_KEY_ACCESS   0x5555u
#define LSI_HZ            32000u
#define IWDG_PR_DIV4      0u          /* 32 kHz / 4 = 8 kHz, 125 us per count */

void wdt_init(void)
{
#if CFG_IWDG_ENABLE
    /* Set or clear explicitly: the debug probe (ST-Link GDB server, OpenOCD) often sets this
     * bit itself when it connects, so "leave it alone" would still mean frozen. */
#if CFG_IWDG_FREEZE_IN_DEBUG
    DBGMCU->APB1FZR1 |= DBGMCU_APB1FZR1_DBG_IWDG_STOP;
#else
    DBGMCU->APB1FZR1 &= ~DBGMCU_APB1FZR1_DBG_IWDG_STOP;
#endif
    uint32_t reload = (CFG_IWDG_TIMEOUT_MS * (LSI_HZ / 4u)) / 1000u;
    if (reload == 0u)      { reload = 1u; }
    if (reload > 0x1000u)  { reload = 0x1000u; }   /* 12-bit RLR: max 512 ms at /4 */

    IWDG->KR  = IWDG_KEY_ENABLE;      /* starts LSI and the counter */
    IWDG->KR  = IWDG_KEY_ACCESS;      /* unlock PR / RLR */
    IWDG->PR  = IWDG_PR_DIV4;
    IWDG->RLR = reload - 1u;
    while ((IWDG->SR & (IWDG_SR_PVU | IWDG_SR_RVU)) != 0u) { }
    IWDG->KR  = IWDG_KEY_RELOAD;
#endif
}

void wdt_kick(void)
{
#if CFG_IWDG_ENABLE
    IWDG->KR = IWDG_KEY_RELOAD;
#endif
}

bool wdt_caused_last_reset(void)
{
    return reset_cause() == RESET_IWDG;
}

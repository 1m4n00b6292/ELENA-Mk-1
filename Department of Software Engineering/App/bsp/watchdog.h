/**
 * @file    watchdog.h
 * @brief   IWDG wrapper controlled by CFG_IWDG_ENABLE in config.h.
 *          With CFG_IWDG_ENABLE = 0 every call is a no-op and the IWDG never starts.
 */
#ifndef ELENA_WATCHDOG_H
#define ELENA_WATCHDOG_H

#include <stdbool.h>

/** Start the IWDG (if enabled). Call once, as late in init as possible. */
void wdt_init(void);
/** Reload the IWDG counter. Call from the control task, well inside the timeout. */
void wdt_kick(void);
/** True if the last reset was caused by the IWDG. Valid after reset_init(). */
bool wdt_caused_last_reset(void);

#endif /* ELENA_WATCHDOG_H */

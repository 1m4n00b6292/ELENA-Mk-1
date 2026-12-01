/**
 * @file    bsp.h
 * @brief   L1 BSP entry point. Include this from upper layers; it pulls in every BSP module.
 */
#ifndef ELENA_BSP_H
#define ELENA_BSP_H

#include "bsp_dbg.h"
#include "bsp_fault.h"
#include "bsp_leds.h"
#include "bsp_reset.h"
#include "bsp_time.h"
#include "watchdog.h"

/** Bring up L1 after the CubeMX MX_xxx_Init() calls: reset cause, fault capture, LEDs,
 *  microsecond clock, boot banner, report of a fault from the previous run.
 *  Does not start the IWDG; call wdt_init() last. */
void bsp_init(void);

/** Bench/background work for the super-loop until FreeRTOS arrives (phase 2):
 *  heartbeat LED at 1 Hz and the watchdog kick. Call as often as possible. */
void bsp_poll(void);
/** Bench test (CFG_TEST_FAULT 1): BusFault 5 s after boot. Called by bsp_poll() and, under FreeRTOS, by the heartbeat task. */
void bsp_test_fault_check(void);

#endif /* ELENA_BSP_H */

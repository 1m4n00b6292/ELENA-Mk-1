/**
 * @file    config.h
 * @brief   ELENA Mk1 build-time switches. Edit here, rebuild, flash.
 *
 * Shipped with both watchdogs OFF for bench work without a Pi 5.
 * Set CFG_IWDG_ENABLE and CFG_HOST_WDT_ENABLE to 1 before running on the robot.
 * Without a Pi, drive from the UART console (`ctl uart`).
 */
#ifndef ELENA_CONFIG_H
#define ELENA_CONFIG_H

/* ---------------------------------------------------------------- Build info */

#define FW_VERSION_STR              "0.5.0"   /* 0.1 L1 BSP, 0.2 L2 RTOS + bus drivers, 0.3 L3 device drivers, 0.4 L4 Pi link + params, 0.5 L5 control */

/* ---------------------------------------------------------------- Faults (L1 BSP) */

/** After a CPU fault (HardFault, MemManage, BusFault, UsageFault) the BSP prints a
 *  register dump on USART1 and stores it in backup SRAM.
 *  1 = then reset the MCU (robot), 0 = stop and blink LED_3 (bench, debugger can attach). */
#define CFG_FAULT_RESET             0
/** Trap integer divide-by-zero as a UsageFault instead of returning 0. */
#define CFG_TRAP_DIV_BY_ZERO        1
/** Bench test only: 1 = trigger a deliberate BusFault 5 s after boot to check the fault dump. */
#define CFG_TEST_FAULT              0
/** Bench test only: 1 = hang on purpose 5 s after boot (interrupts off), so the IWDG must reset the MCU.
 *  Needs CFG_IWDG_ENABLE 1. Same as the shell command `wdtstall`, but needs no UART input. */
#define CFG_TEST_IWDG               0

/** Motor drivers that must be on the bus (bit 0 = node 1 ... bit 3 = node 4). A missing one shows LED_3
 *  blink code 1-1. Set 0 on a bench with no drivers or emulator, so the code does not hide others. */
#define CFG_DRV_EXPECTED_MASK       0x0Fu

#define CFG_LED_UART_RX             1   /* 1: LED_2 flashes on every byte received on the UART console (until L5 uses LED_2 for ARMED) */

/* ---------------------------------------------------------------- Watchdogs */

/** Independent hardware watchdog (IWDG, LSI). Resets the MCU if the firmware stalls.
 *  1 = on, 0 = off. Once started it cannot be stopped until the next reset. */
#define CFG_IWDG_ENABLE             1   /* bench default: no Pi yet */
/** IWDG timeout in ms (1 .. 512 with the /4 prescaler, 32 kHz LSI). */
#define CFG_IWDG_TIMEOUT_MS         100u
/** Freeze the IWDG while the core is halted by the debugger (breakpoints). */
#define CFG_IWDG_FREEZE_IN_DEBUG    0

/** Host (Pi SPI link) watchdog: HOST_TIMEOUT fault when no valid SPI frame
 *  arrives for CFG_HOST_TIMEOUT_MS. 0 = never raise HOST_TIMEOUT (bench without a Pi). */
#define CFG_HOST_WDT_ENABLE         0   /* bench default: no Pi yet */
#define CFG_HOST_TIMEOUT_MS         500u
/** Ramp to zero when the newest drive command (SPI or console) is older than this. */
#define CFG_CMD_STALE_MS            200u

#endif /* ELENA_CONFIG_H */

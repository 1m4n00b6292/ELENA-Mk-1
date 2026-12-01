/**
 * @file    status_led.h
 * @brief   Fault LED (LED_3, PC1, D4 on the HAT) as a live blink-code display, like a PC mainboard's
 *          POST LED. Each fault has its own pattern of long and short flashes followed by a pause.
 *          Faults are checked every 20 ms, so a code stops as soon as its cause is fixed. Several faults
 *          at once are shown one after the other.
 *
 *          The number of LONG flashes is the subsystem, the number of SHORT flashes is the problem:
 *
 *            code   pattern            meaning
 *            1-1    long  short        motor driver offline (an expected node not heard for 300 ms)
 *            1-2    long  short short  motor driver reports FAULT or E-STOP
 *            2-1    long long short    CAN bus-off
 *            2-2    long long short short  CAN error-passive: frames not ACKed (no other node, cable, termination)
 *            3-1    long x3 short      IMU not answering (unplugged, loose wire, no fresh data)
 *            4-1    long x4 short      boot self-test failed (CRC, UART or CAN controller): internal, stays
 *                                      until a `selftest` passes
 *            5-1    long x5 short      console UART receiver not running for 200 ms (USART/DMA stopped)
 *
 *          Long = 0.9 s on, short = 0.25 s on, 0.4 s off between flashes, 3 s off between codes.
 *          Not part of this scheme: a CPU fault or RTOS assert blinks LED_3 fast and without pause
 *          (fault handler, firmware stopped). LED off = no fault.
 */
#ifndef ELENA_STATUS_LED_H
#define ELENA_STATUS_LED_H

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    SL_DRV_OFFLINE = 0,
    SL_DRV_FAULT,
    SL_CAN_BUSOFF,
    SL_CAN_PASSIVE,
    SL_IMU_DEAD,
    SL_SELFTEST,
    SL_UART_RX,
    SL_COUNT
} sl_fault_t;

/** Record the boot self-test result (fail mask from selftest_run). IMU failures are left out here,
 *  because the live IMU check (code 3-1) covers them and clears by itself. */
void status_led_set_selftest(uint32_t fails);

/** Call every @p ms milliseconds (the heartbeat task, 20 ms). Checks faults and drives LED_3. */
void status_led_tick(uint32_t ms);

/** Bit mask of active faults (1u << sl_fault_t). */
uint32_t status_led_active(void);

/** Long/short counts and text for the console. */
void status_led_describe(sl_fault_t f, uint8_t *longs, uint8_t *shorts, const char **text);

#endif /* ELENA_STATUS_LED_H */

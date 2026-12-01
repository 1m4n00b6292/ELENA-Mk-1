/**
 * @file    selftest.h
 * @brief   Boot self-test of the L2 bus drivers. Runs in a task (needs the scheduler).
 *          Prints one PASS/FAIL line per check on the UART.
 */
#ifndef ELENA_SELFTEST_H
#define ELENA_SELFTEST_H

#include <stdint.h>

enum {
    ST_CRC16_SW  = 1u << 0,
    ST_CRC16_HW  = 1u << 1,
    ST_CRC8      = 1u << 2,
    ST_CAN_LOOP  = 1u << 3,
    ST_CAN_FILT  = 1u << 4,
    ST_UART_TX   = 1u << 5,
    ST_IMU_WHOAMI = 1u << 6,
};

/** @return bit mask of the checks that FAILED (0 = all passed). */
uint32_t selftest_run(void);

#endif /* ELENA_SELFTEST_H */

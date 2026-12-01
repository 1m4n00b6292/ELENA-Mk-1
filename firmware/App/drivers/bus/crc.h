/**
 * @file    crc.h
 * @brief   L2: checksums used by the links.
 *          CRC-16/CCITT-FALSE for SPI frames (poly 0x1021, init 0xFFFF, no reflect, no xorout, check 0x29B1),
 *          computed by the CRC peripheral, with a table-free software version for unit tests and cross-checks.
 *          CRC-8/SAE-J1850 for CAN payloads (poly 0x1D, init 0xFF, xorout 0xFF, check 0x4B), software only.
 */
#ifndef ELENA_CRC_H
#define ELENA_CRC_H

#include <stddef.h>
#include <stdint.h>

#define CRC16_CHECK_VALUE   0x29B1u   /* of "123456789" */
#define CRC8_CHECK_VALUE    0x4Bu     /* of "123456789" */

/** CRC-16/CCITT-FALSE on the CRC peripheral. Safe from tasks and from ISRs (short critical section). */
uint16_t crc16_ccitt(const void *data, size_t len);
/** Same result in software. Used on the PC and to verify the peripheral at boot. */
uint16_t crc16_ccitt_sw(const void *data, size_t len);
/** CRC-8/SAE-J1850. */
uint8_t  crc8_j1850(const void *data, size_t len);

#endif /* ELENA_CRC_H */

/**
 * @file    crc_sw.c
 * @brief   Software CRCs. No hardware or RTOS dependency, so the PC unit tests build this file as is.
 */
#include "crc.h"

uint16_t crc16_ccitt_sw(const void *data, size_t len)
{
    const uint8_t *p = (const uint8_t *)data;
    uint16_t crc = 0xFFFFu;
    while (len--) {
        crc ^= (uint16_t)((uint16_t)*p++ << 8);
        for (unsigned i = 0; i < 8u; i++) {
            crc = (crc & 0x8000u) ? (uint16_t)((crc << 1) ^ 0x1021u) : (uint16_t)(crc << 1);
        }
    }
    return crc;
}

uint8_t crc8_j1850(const void *data, size_t len)
{
    const uint8_t *p = (const uint8_t *)data;
    uint8_t crc = 0xFFu;
    while (len--) {
        crc ^= *p++;
        for (unsigned i = 0; i < 8u; i++) {
            crc = (crc & 0x80u) ? (uint8_t)((crc << 1) ^ 0x1Du) : (uint8_t)(crc << 1);
        }
    }
    return (uint8_t)(crc ^ 0xFFu);
}

/**
 * @file    test_crc.c
 * @brief   PC unit test of the software CRCs against the check values and the frame spec examples.
 *          Build and run: see tests/host/CMakeLists.txt
 */
#include <stdio.h>
#include <string.h>
#include "crc.h"

static int failures;

#define EXPECT_EQ(what, got, want)                                                       \
    do {                                                                                 \
        unsigned g_ = (unsigned)(got), w_ = (unsigned)(want);                            \
        printf("%-48s 0x%04X  %s\n", what, g_, g_ == w_ ? "ok" : "FAIL");               \
        if (g_ != w_) { failures++; }                                                    \
    } while (0)

int main(void)
{
    static const char check[] = "123456789";

    /* Spec SPI example 1: DRIVE_TWIST, SEQ 0x2A -> CRC 0x2ED3 */
    unsigned char drive[64] = { 0xA5, 0x01, 0x01, 0x2A, 0x08, 0x00, 0xF4, 0x01, 0x00, 0x00, 0x38, 0xFF };
    /* Spec SPI example 2: TELEMETRY -> CRC 0x4EC0 */
    static const unsigned char telem[62] = {
        0xA5,0x01,0x80,0x91,0x38,0x00,0x2A,0x00,0x02,0x0F,0x00,0x00,0x00,0x00,0x4E,0x61,
        0xBC,0x00,0x78,0x00,0xDD,0xFF,0xFE,0x1F,0x0C,0x00,0xFC,0xFF,0x42,0x00,0x5A,0x0A,
        0x36,0x06,0x40,0x06,0x31,0x06,0x4A,0x06,0xFA,0x27,0x00,0x00,0x46,0x28,0x00,0x00,
        0xCE,0x27,0x00,0x00,0xA2,0x28,0x00,0x00,0x12,0x13,0x11,0x15,0x6F,0x09 };
    /* Spec CAN examples */
    static const unsigned char can202[7] = { 0x40, 0x06, 0x02, 0x37, 0x00, 0x00, 0x00 };
    static const unsigned char can282[7] = { 0x36, 0x06, 0xB6, 0x00, 0xFE, 0xD0, 0x37 };

    EXPECT_EQ("CRC16 check \"123456789\"",            crc16_ccitt_sw(check, 9), 0x29B1);
    EXPECT_EQ("CRC16 spec DRIVE_TWIST frame",         crc16_ccitt_sw(drive, 62), 0x2ED3);
    EXPECT_EQ("CRC16 spec TELEMETRY frame",           crc16_ccitt_sw(telem, 62), 0x4EC0);
    EXPECT_EQ("CRC16 empty input = init",             crc16_ccitt_sw("", 0), 0xFFFF);
    EXPECT_EQ("CRC8 J1850 check \"123456789\"",       crc8_j1850(check, 9), 0x4B);
    EXPECT_EQ("CRC8 spec 0x202 SPEED_CMD",            crc8_j1850(can202, 7), 0x12);
    EXPECT_EQ("CRC8 spec 0x282 FEEDBACK",             crc8_j1850(can282, 7), 0xE4);

    printf(failures ? "\n%d FAILED\n" : "\nall passed\n", failures);
    return failures ? 1 : 0;
}

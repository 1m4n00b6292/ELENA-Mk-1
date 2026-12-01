/**
 * @file    selftest.c
 * @brief   Boot self-test, see selftest.h. Test vectors come from the frame spec examples.
 */
#include "selftest.h"
#include <stdbool.h>
#include <stdio.h>
#include <string.h>
#include "FreeRTOS.h"
#include "task.h"
#include "can_bus.h"
#include "crc.h"
#include "spi_bus.h"
#include "uart_dma.h"

#define ICM42688_REG_WHO_AM_I   0x75u
#define ICM42688_WHO_AM_I       0x47u
#define SPI_READ                0x80u

static uint32_t fails;

static void report(uint32_t bit, bool ok, const char *what)
{
    uart_printf("  [%s] %s\n", ok ? "PASS" : "FAIL", what);
    if (!ok) {
        fails |= bit;
    }
}

static void test_crc(void)
{
    static const char check[] = "123456789";
    /* SPI frame example from the spec: DRIVE_TWIST, SEQ 0x2A, CRC 0x2ED3 in bytes 62..63 (LE). */
    uint8_t frame[64] = { 0xA5, 0x01, 0x01, 0x2A, 0x08, 0x00, 0xF4, 0x01, 0x00, 0x00, 0x38, 0xFF };
    frame[62] = 0xD3; frame[63] = 0x2E;
    /* CAN example from the spec: ID 0x202, CRC8 0x12 over bytes 0..6. */
    static const uint8_t can202[7] = { 0x40, 0x06, 0x02, 0x37, 0x00, 0x00, 0x00 };
    char line[80];

    uint16_t sw = crc16_ccitt_sw(check, 9);
    snprintf(line, sizeof(line), "CRC16 software \"123456789\" = 0x%04X (want 0x29B1)", sw);
    report(ST_CRC16_SW, sw == CRC16_CHECK_VALUE, line);

    uint16_t hw  = crc16_ccitt(check, 9);
    uint16_t hwf = crc16_ccitt(frame, 62);
    snprintf(line, sizeof(line), "CRC16 peripheral 0x%04X, spec frame 0x%04X (want 0x29B1, 0x2ED3)", hw, hwf);
    report(ST_CRC16_HW, hw == CRC16_CHECK_VALUE && hwf == 0x2ED3u, line);

    uint8_t c8  = crc8_j1850(check, 9);
    uint8_t c8f = crc8_j1850(can202, 7);
    snprintf(line, sizeof(line), "CRC8 J1850 0x%02X, spec 0x202 frame 0x%02X (want 0x4B, 0x12)", c8, c8f);
    report(ST_CRC8, c8 == CRC8_CHECK_VALUE && c8f == 0x12u, line);
}

/* Drain anything left in the RX queue. */
static void can_flush_rx(void)
{
    can_frame_t f;
    while (can_bus_receive(&f, 0)) { }
}

static void test_can(void)
{
    static const uint8_t a[8] = { 0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88 };
    static const uint8_t b[4] = { 0xDE, 0xAD, 0xBE, 0xEF };
    can_frame_t f;
    bool ok;

    if (!can_bus_start(CAN_MODE_LOOPBACK)) {
        report(ST_CAN_LOOP, false, "CAN internal loopback: FDCAN did not start");
        return;
    }
    can_flush_rx();

    /* 0x281 FEEDBACK -> FIFO0, 0x301 STATUS -> FIFO1 */
    ok = can_bus_send(0x281, a, 8) && can_bus_receive(&f, pdMS_TO_TICKS(20))
         && f.id == 0x281 && f.dlc == 8 && f.fifo == 0 && memcmp(f.data, a, 8) == 0;
    ok = ok && can_bus_send(0x301, b, 4) && can_bus_receive(&f, pdMS_TO_TICKS(20))
         && f.id == 0x301 && f.dlc == 4 && f.fifo == 1 && memcmp(f.data, b, 4) == 0;
    report(ST_CAN_LOOP, ok, "CAN internal loopback 0x281 -> FIFO0, 0x301 -> FIFO1");

    /* 0x202 SPEED_CMD and 0x7FF are ours/unknown: the filters must drop them. */
    ok = can_bus_send(0x202, a, 8) && can_bus_send(0x7FF, a, 2) && !can_bus_receive(&f, pdMS_TO_TICKS(20));
    report(ST_CAN_FILT, ok, "CAN filters reject 0x202 and 0x7FF");

    if (!can_bus_start(CAN_MODE_NORMAL)) {
        report(ST_CAN_LOOP, false, "CAN back to normal mode");
    }
}

static void test_uart(void)
{
    static const char probe[] = "  UART DMA probe 0123456789abcdefghijklmnopqrstuvwxyz\r\n";
    size_t n = uart_write(probe, sizeof(probe) - 1u, pdMS_TO_TICKS(100));
    uart_flush(pdMS_TO_TICKS(100));
    uart_stats_t s;
    uart_get_stats(&s);
    report(ST_UART_TX, n == sizeof(probe) - 1u && s.tx_dropped == 0u, "UART TX through DMA, nothing dropped");
}

static void test_imu(void)
{
    uint8_t who = 0;
    char line[80];
    /* The ICM-42688 locks to SPI on the first CS edge; the first read may be discarded. */
    (void)spi_bus_read(SPI_DEV_IMU, ICM42688_REG_WHO_AM_I | SPI_READ, &who, 1, pdMS_TO_TICKS(10));
    spi_status_t r = spi_bus_read(SPI_DEV_IMU, ICM42688_REG_WHO_AM_I | SPI_READ, &who, 1, pdMS_TO_TICKS(10));
    snprintf(line, sizeof(line), "SPI3 ICM-42688 WHO_AM_I = 0x%02X (want 0x47), status %d", who, (int)r);
    report(ST_IMU_WHOAMI, r == SPI_OK && who == ICM42688_WHO_AM_I, line);
}

uint32_t selftest_run(void)
{
    fails = 0;
    uart_puts("Self-test:\n");
    test_crc();
    test_uart();
    test_can();
    test_imu();
    uart_printf("Self-test %s (fail mask 0x%02lX)\n", fails ? "FAILED" : "passed", (unsigned long)fails);
    return fails;
}

/**
 * @file    test_spi_proto.c
 * @brief   PC unit test of the Pi <-> H562 SPI frames against the frame spec examples.
 *          Build and run: see tests/host/CMakeLists.txt
 */
#include <stdio.h>
#include <string.h>
#include "spi_proto.h"

static int failures;

#define CHECK(what, cond)                                                   \
    do {                                                                    \
        const int ok_ = (cond);                                             \
        printf("%-60s %s\n", what, ok_ ? "ok" : "FAIL");                    \
        if (!ok_) { failures++; }                                           \
    } while (0)

int main(void)
{
    /* Spec example: DRIVE_TWIST, SEQ 0x2A, vx 500, wz -200, CRC 0x2ED3 */
    uint8_t drive[64] = { 0xA5, 0x01, 0x01, 0x2A, 0x08, 0x00, 0xF4, 0x01, 0x00, 0x00, 0x38, 0xFF };
    drive[62] = 0xD3; drive[63] = 0x2E;
    sp_cmd_t c;
    CHECK("parse spec DRIVE_TWIST example -> OK", sp_parse_cmd(drive, &c) == SP_ACK_OK);
    CHECK("  type 0x01, seq 0x2A, vx 500, vy 0, wz -200, accel 0",
          c.type == SP_T_DRIVE_TWIST && c.seq == 0x2A && c.u.twist.vx == 500 && c.u.twist.vy == 0 &&
          c.u.twist.wz == -200 && c.u.twist.accel_max == 0);

    uint8_t built[64];
    const uint8_t pl[8] = { 0xF4, 0x01, 0x00, 0x00, 0x38, 0xFF, 0x00, 0x00 };
    sp_build_frame(built, SP_T_DRIVE_TWIST, 0x2A, 0, pl, 8);
    CHECK("build DRIVE_TWIST == spec bytes (CRC D3 2E)", memcmp(built, drive, 64) == 0);

    uint8_t bad[64];
    memcpy(bad, drive, 64); bad[7] ^= 0x10;
    CHECK("one flipped payload bit -> bad CRC", sp_parse_cmd(bad, &c) == SP_ACK_BAD_CRC && c.seq == 0x2A);
    memcpy(bad, drive, 64); bad[0] = 0x5A;
    CHECK("wrong SOF -> bad CRC/header", sp_parse_cmd(bad, &c) == SP_ACK_BAD_CRC);

    sp_build_frame(built, 0x05, 1, 0, NULL, 0);
    CHECK("unknown TYPE 0x05 -> unknown type", sp_parse_cmd(built, &c) == SP_ACK_UNKNOWN_TYPE);
    sp_build_frame(built, SP_T_DRIVE_TWIST, 2, 0, pl, 6);
    CHECK("DRIVE_TWIST with LEN 6 -> bad LEN", sp_parse_cmd(built, &c) == SP_ACK_BAD_LEN);

    const uint8_t arm_ok[3] = { 0x52, 0x4D, 1 }, arm_bad[3] = { 0x00, 0x4D, 1 };
    sp_build_frame(built, SP_T_ARM, 3, 0, arm_ok, 3);
    CHECK("ARM key 0x4D52 -> OK, arm 1", sp_parse_cmd(built, &c) == SP_ACK_OK && c.u.arm.arm == 1);
    sp_build_frame(built, SP_T_ARM, 4, 0, arm_bad, 3);
    CHECK("ARM wrong key -> bad key", sp_parse_cmd(built, &c) == SP_ACK_BAD_KEY);
    const uint8_t save_bad[2] = { 0x56, 0x52 }, reboot_ok[3] = { 0x42, 0x52, 0 };
    sp_build_frame(built, SP_T_SAVE_PARAMS, 5, 0, save_bad, 2);
    CHECK("SAVE_PARAMS wrong key -> bad key", sp_parse_cmd(built, &c) == SP_ACK_BAD_KEY);
    sp_build_frame(built, SP_T_REBOOT, 6, 0, reboot_ok, 3);
    CHECK("REBOOT key 0x5242 -> OK", sp_parse_cmd(built, &c) == SP_ACK_OK && c.u.reboot.target == 0);

    const uint8_t setp[6] = { 12, 0, 0xCD, 0xCC, 0x4C, 0x3F };   /* id 12 = 0.8f */
    sp_build_frame(built, SP_T_SET_PARAM, 7, 0, setp, 6);
    CHECK("SET_PARAM id 12 = 0.8", sp_parse_cmd(built, &c) == SP_ACK_OK && c.u.set_param.id == 12 &&
                                   c.u.set_param.value == 0.8f);

    /* Spec example telemetry, CRC 0x4EC0 */
    static const uint8_t want[64] = {
        0xA5,0x01,0x80,0x91,0x38,0x00,0x2A,0x00,0x02,0x0F,0x00,0x00,0x00,0x00,0x4E,0x61,
        0xBC,0x00,0x78,0x00,0xDD,0xFF,0xFE,0x1F,0x0C,0x00,0xFC,0xFF,0x42,0x00,0x5A,0x0A,
        0x36,0x06,0x40,0x06,0x31,0x06,0x4A,0x06,0xFA,0x27,0x00,0x00,0x46,0x28,0x00,0x00,
        0xCE,0x27,0x00,0x00,0xA2,0x28,0x00,0x00,0x12,0x13,0x11,0x15,0x6F,0x09,0xC0,0x4E };
    const sp_telemetry_t t = {
        .ack_seq = 0x2A, .ack_result = 0, .state = SP_ST_ARMED, .drv_online = 0x0F, .faults = 0,
        .time_us = 12345678u, .acc = { 120, -35, 8190 }, .gyr = { 12, -4, 66 }, .imu_temp = 2650,
        .wheel_spd = { 1590, 1600, 1585, 1610 }, .wheel_pos = { 10234, 10310, 10190, 10402 },
        .motor_i = { 18, 19, 17, 21 }, .vbus = 2415 };
    sp_build_telemetry(built, 0x91, 0, &t);
    CHECK("build TELEMETRY == spec example (CRC C0 4E)", memcmp(built, want, 64) == 0);
    if (memcmp(built, want, 64) != 0) {
        for (int i = 0; i < 64; i++) { if (built[i] != want[i]) { printf("    byte %d: got %02X want %02X\n", i, built[i], want[i]); } }
    }

    const sp_param_reply_t r = { .id = 12, .status = SP_PS_OK, .value = 0.8f };
    sp_build_param_reply(built, 9, 0, &r);
    CHECK("PARAM_REPLY: TYPE 0x81, LEN 7, id 12, status 0, 0.8f",
          built[2] == 0x81 && built[4] == 7 && built[6] == 12 && built[7] == 0 && built[8] == 0 &&
          built[9] == 0xCD && built[10] == 0xCC && built[11] == 0x4C && built[12] == 0x3F && built[13] == 0);

    printf("\n%s (%d failure%s)\n", failures ? "FAILED" : "ALL PASS", failures, failures == 1 ? "" : "s");
    return failures ? 1 : 0;
}

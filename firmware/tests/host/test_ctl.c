/**
 * @file    test_ctl.c
 * @brief   PC unit test of the L5 control core: kinematics, ramps, tilt, fault manager, state machine.
 */
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "ctl_core.h"

static int failures;
#define CHECK(what, cond)                                                   \
    do {                                                                    \
        const int ok_ = (cond);                                             \
        printf("%-66s %s\n", what, ok_ ? "ok" : "FAIL");                    \
        if (!ok_) { failures++; }                                           \
    } while (0)
#define NEAR(a, b, tol) (fabsf((float)(a) - (float)(b)) <= (tol))

static const ctl_params_t P = {
    .track_mm = 400, .wheel_diam_mm = 150, .max_rpm = 300, .accel_max = 1000, .cmd_stale_ms = 200,
    .host_timeout_ms = 500, .drv_offline_ms = 30, .vbus_low_v = 20, .vbus_high_v = 30,
    .tilt_max_deg = 30, .tilt_time_ms = 200, .invert_mask = 0,
};

static ctl_t C;
static ctl_in_t I;
static ctl_out_t O;
static uint32_t T;

static void healthy(void)
{
    memset(&I, 0, sizeof(I));
    I.expected_mask = 0x0F;
    I.vbus_valid = true; I.vbus_v = 24.0f;
    I.imu_valid = true; I.acc_g[2] = 1.0f;
    I.host_age_ms = 5;
}

static void step(unsigned n)
{
    for (unsigned k = 0; k < n; k++) { T += 10; I.now_ms = T; ctl_step(&C, &I, &O); }
}

static void fresh(void)
{
    T = 100000; ctl_init(&C, &P); healthy();
    step(110);          /* past the 1 s boot grace */
}

int main(void)
{
    float l, r, vx, wz;

    /* ---- kinematics ---- */
    ctl_twist_to_rpm(&P, 500, 0, &l, &r);
    CHECK("500 mm/s straight -> 63.66 rpm both sides", NEAR(l, 63.662f, 0.01f) && NEAR(r, 63.662f, 0.01f));
    ctl_twist_to_rpm(&P, 500, -0.2f, &l, &r);
    CHECK("spec example 500 mm/s, -0.2 rad/s -> L 68.75, R 58.57 rpm", NEAR(l, 68.755f, 0.01f) && NEAR(r, 58.569f, 0.01f));
    ctl_twist_to_rpm(&P, 0, 1.0f, &l, &r);
    CHECK("spin in place 1 rad/s -> L -25.46, R +25.46 rpm", NEAR(l, -25.465f, 0.01f) && NEAR(r, 25.465f, 0.01f));
    ctl_twist_to_rpm(&P, 5000, 2.0f, &l, &r);
    CHECK("saturation: fastest side exactly at max_rpm", NEAR(fmaxf(fabsf(l), fabsf(r)), 300.0f, 0.01f));
    CHECK("saturation keeps the curvature (L/R ratio)", NEAR(l / r, (5000.0f - 400.0f) / (5000.0f + 400.0f), 1e-4f));
    ctl_rpm_to_twist(&P, 68.755f, 58.569f, &vx, &wz);
    CHECK("inverse kinematics round trip", NEAR(vx, 500.0f, 0.05f) && NEAR(wz, -0.2f, 1e-4f));
    CHECK("slew limits the step", ctl_slew(0, 100, 10) == 10 && ctl_slew(0, -100, 10) == -10 && ctl_slew(5, 8, 10) == 8);
    { float a[3] = { 0, 0, 1 };        CHECK("tilt level = 0 deg", NEAR(ctl_tilt_deg(a), 0, 0.01f)); }
    { float a[3] = { 0.5f, 0, 0.866f }; CHECK("tilt 30 deg", NEAR(ctl_tilt_deg(a), 30, 0.05f)); }
    { float a[3] = { 0, -1, 0 };       CHECK("tilt on its side = 90 deg", NEAR(ctl_tilt_deg(a), 90, 0.01f)); }

    /* ---- boot and arming ---- */
    T = 100000; ctl_init(&C, &P); healthy();
    step(1);
    CHECK("first step: DISARMED, CAN disable sent, coast", O.state == CTL_ST_DISARMED && (O.can_ctl & CTL_CAN_DISABLE) && O.mode == CTL_MODE_COAST);
    I.fb_age_ms[2] = UINT32_MAX;
    step(110);
    CHECK("driver 3 silent after boot grace -> DRV3_OFFLINE, FAULT", (O.faults & F_DRV_OFFLINE(3)) && O.state == CTL_ST_FAULT && O.mode == CTL_MODE_BRAKE);
    CHECK("ARM refused in FAULT", ctl_cmd_arm(&C, CTL_SRC_SPI, true) == ARM_STATE);
    ctl_cmd_clear(&C, 0xFFFFFFFFu); step(1);
    CHECK("CLEAR while still offline: stays FAULT", O.state == CTL_ST_FAULT);
    I.fb_age_ms[2] = 5; step(1); ctl_cmd_clear(&C, 0xFFFFFFFFu); step(1);
    CHECK("CLEAR after it returns: DISARMED, faults 0", O.state == CTL_ST_DISARMED && O.faults == 0);

    fresh();
    CHECK("ARM from SPI -> OK", ctl_cmd_arm(&C, CTL_SRC_SPI, true) == ARM_OK);
    step(1);
    CHECK("ARMED: CAN enable sent, speed mode, setpoints 0", O.state == CTL_ST_ARMED && (O.can_ctl & CTL_CAN_ENABLE) && O.mode == CTL_MODE_SPEED && O.setpoint[0] == 0);
    CHECK("DRIVE from the console refused (SPI owns motion)", ctl_cmd_twist(&C, CTL_SRC_UART, T, 300, 0, 0) == CTL_REFUSED);

    /* ---- ramp ---- */
    ctl_cmd_twist(&C, CTL_SRC_SPI, T, 500, 0, 0); step(1);
    CHECK("ramp: 10 ms at 1000 mm/s^2 -> 10 mm/s", NEAR(O.vx_mm_s, 10.0f, 0.01f));
    for (int k = 0; k < 6; k++) { ctl_cmd_twist(&C, CTL_SRC_SPI, T, 500, 0, 0); step(10); }
    CHECK("after 0.5 s: 500 mm/s, setpoint 637 (63.7 rpm)", NEAR(O.vx_mm_s, 500.0f, 0.01f) && O.setpoint[0] == 637 && O.setpoint[3] == 637);
    CHECK("no CMD_STALE while commands keep coming", !(O.faults & F_CMD_STALE));

    /* ---- stale command ---- */
    step(21);
    CHECK("no command for 210 ms -> CMD_STALE, still ARMED", (O.faults & F_CMD_STALE) && O.state == CTL_ST_ARMED);
    CHECK("... and ramping down", O.vx_mm_s < 500.0f);
    ctl_cmd_twist(&C, CTL_SRC_SPI, T, 500, 0, 0); step(1);
    CHECK("next command clears CMD_STALE", !(O.faults & F_CMD_STALE));

    /* ---- e-stop ---- */
    ctl_cmd_estop(&C); step(1);
    CHECK("ESTOP: state ESTOP, CAN e-stop, brake, bit 14", O.state == CTL_ST_ESTOP && (O.can_ctl & CTL_CAN_ESTOP) && O.mode == CTL_MODE_BRAKE && (O.faults & F_ESTOP));
    CHECK("ARM refused while e-stopped", ctl_cmd_arm(&C, CTL_SRC_SPI, true) != ARM_OK);
    ctl_cmd_clear(&C, F_ESTOP); step(1);
    CHECK("CLEAR ESTOP: DISARMED, CAN clear sent", O.state == CTL_ST_DISARMED && (O.can_ctl & CTL_CAN_CLEAR));
    I.drv_fault_mask = 0x0F; step(5);
    CHECK("drivers still report e-stop during the 300 ms grace: ignored", O.state == CTL_ST_DISARMED);
    I.drv_fault_mask = 0; step(30);
    CHECK("ARM again after the clear", ctl_cmd_arm(&C, CTL_SRC_SPI, true) == ARM_OK);

    /* ---- driver fault while driving: brake ---- */
    step(1); ctl_cmd_twist(&C, CTL_SRC_SPI, T, 300, 0, 0); step(20);
    I.drv_fault_mask = 0x02; step(1);
    CHECK("driver 2 fault while driving -> FAULT, brake at once", O.state == CTL_ST_FAULT && O.mode == CTL_MODE_BRAKE && (O.faults & F_DRV_FAULT(2)));
    I.drv_fault_mask = 0; ctl_cmd_clear(&C, F_DRV_FAULT(2)); step(1);
    CHECK("CLEAR -> DISARMED, CAN clear", O.state == CTL_ST_DISARMED);

    /* ---- host timeout ---- */
    fresh(); I.host_check = true;
    ctl_cmd_arm(&C, CTL_SRC_SPI, true); step(1);
    ctl_cmd_twist(&C, CTL_SRC_SPI, T, 400, 0, 0); step(19);
    ctl_cmd_twist(&C, CTL_SRC_SPI, T, 400, 0, 0); step(19);
    I.host_age_ms = 600; step(1);
    CHECK("HOST_TIMEOUT while ARMED -> DISARMED, still ramping down", O.state == CTL_ST_DISARMED && (O.faults & F_HOST_TIMEOUT) && O.mode == CTL_MODE_SPEED);
    step(60);
    CHECK("... then coast and CAN disable once stopped", O.mode == CTL_MODE_COAST);
    CHECK("ARM refused until CLEAR", ctl_cmd_arm(&C, CTL_SRC_SPI, true) == ARM_FAULTS);
    I.host_age_ms = 5; step(1); ctl_cmd_clear(&C, F_HOST_TIMEOUT); step(1);
    CHECK("frames back + CLEAR -> ARM ok", ctl_cmd_arm(&C, CTL_SRC_SPI, true) == ARM_OK);

    /* ---- VBUS low: ramp, then FAULT brake hold ---- */
    fresh(); ctl_cmd_arm(&C, CTL_SRC_SPI, true); step(1);
    for (int k = 0; k < 5; k++) { ctl_cmd_twist(&C, CTL_SRC_SPI, T, 400, 0, 0); step(10); }
    I.vbus_v = 18.0f; ctl_cmd_twist(&C, CTL_SRC_SPI, T, 400, 0, 0); step(5);
    CHECK("VBUS low for 50 ms: debounced, no fault yet", !(O.faults & F_VBUS_LOW));
    step(6);
    CHECK("after 100 ms: VBUS_LOW, FAULT, ramping (speed mode)", (O.faults & F_VBUS_LOW) && O.state == CTL_ST_FAULT && O.mode == CTL_MODE_SPEED);
    step(60);
    CHECK("... stopped, brake hold", O.mode == CTL_MODE_BRAKE);

    /* ---- tilt ---- */
    fresh(); I.acc_g[0] = 0.7071f; I.acc_g[2] = 0.7071f; step(10);
    CHECK("45 deg for 100 ms: no TILT yet", !(O.faults & F_TILT));
    step(40);
    CHECK("45 deg for 0.5 s: TILT, FAULT", (O.faults & F_TILT) && O.state == CTL_ST_FAULT);

    /* ---- misc ---- */
    T = 100000; ctl_init(&C, &P); healthy(); I.wdt_reset = true; step(1); I.wdt_reset = false; step(110);
    CHECK("watchdog reset: WDT_RESET latched, ARM refused", (O.faults & F_WDT_RESET) && ctl_cmd_arm(&C, CTL_SRC_SPI, true) == ARM_FAULTS);
    ctl_cmd_clear(&C, F_WDT_RESET); step(1);
    CHECK("CLEAR WDT_RESET -> ARM ok", ctl_cmd_arm(&C, CTL_SRC_SPI, true) == ARM_OK);

    fresh(); I.params_invalid = true; step(1);
    CHECK("PARAM_INVALID: ARM refused", ctl_cmd_arm(&C, CTL_SRC_SPI, true) == ARM_PARAMS);

    fresh(); CHECK("ctl uart while DISARMED ok", ctl_set_owner(&C, CTL_SRC_UART) == CTL_OK);
    CHECK("then SPI ARM refused (not owner)", ctl_cmd_arm(&C, CTL_SRC_SPI, true) == ARM_NOT_OWNER);
    CHECK("console ARM ok", ctl_cmd_arm(&C, CTL_SRC_UART, true) == ARM_OK);
    CHECK("ctl change refused while ARMED", ctl_set_owner(&C, CTL_SRC_SPI) == CTL_REFUSED);
    CHECK("disarm from the other link is allowed", ctl_cmd_arm(&C, CTL_SRC_SPI, false) == ARM_OK);

    { ctl_params_t q = P; q.invert_mask = 0x0A; fresh(); ctl_set_params(&C, &q);
      ctl_cmd_arm(&C, CTL_SRC_SPI, true); step(1);
      for (int k = 0; k < 6; k++) { ctl_cmd_twist(&C, CTL_SRC_SPI, T, 500, 0, 0); step(10); }
      CHECK("invert mask 0x0A: wheels 2 and 4 get the negative setpoint",
            O.setpoint[0] == 637 && O.setpoint[1] == -637 && O.setpoint[2] == 637 && O.setpoint[3] == -637); }

    fresh(); I.spi_bad_total = 11; step(1);
    CHECK("11 bad SPI frames within 1 s -> SPI_CRC_BURST", O.faults & F_SPI_CRC_BURST);
    step(250);
    CHECK("clears itself after a clean second", !(O.faults & F_SPI_CRC_BURST));

    printf(failures ? "%d FAILED\n" : "ALL PASS\n", failures);
    return failures ? 1 : 0;
}

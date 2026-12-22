/**
 * @file    control_task.h
 * @brief   L5 control task (priority 5, every 10 ms): reads drivers, IMU, CAN and SPI link state, runs the
 *          control core (App/control/ctl_core.c) and sends SPEED_CMD to every fitted driver
 *          (parameter drv_fitted) at 100 Hz, with MODE coast or brake when nothing may move, so the drivers
 *          always see a live master.
 *
 * Commands come from the SPI link (link_app.c) and the console (link_console.c). They are thread safe.
 */
#ifndef ELENA_CONTROL_TASK_H
#define ELENA_CONTROL_TASK_H

#include <stdbool.h>
#include <stdint.h>
#include "ctl_core.h"

/** What TELEMETRY and `status` report, refreshed every 10 ms. */
typedef struct {
    uint8_t  state;
    uint32_t faults;
    uint8_t  drv_online;
    uint8_t  drv_fitted;        /* drivers in use, bit n-1. Not 0x0F = test mode */
    int16_t  wheel_spd[4];      /* 0.1 rpm, measured */
    int32_t  wheel_pos[4];
    uint8_t  motor_i[4];        /* 0.1 A */
    uint16_t vbus;              /* 10 mV, from the first fitted driver that reports it */
    /* for the console */
    float    i_max_a;           /* highest of the fitted drivers, compared with the protection limits */
    float    t_drv_max_c, t_mot_max_c;  /* CTL_T_NONE = no reading */
    uint8_t  mode;
    int16_t  setpoint[4];
    float    tilt_deg, vx_mm_s, wz_rad_s;
    ctl_src_t owner;
    uint32_t step_us_max;       /* longest control step */
} ctl_snap_t;

void control_start(void);
bool control_running(void);
/** Increments every step; the heartbeat task kicks the IWDG only while it moves. */
uint32_t control_alive(void);

ctl_arm_why_t control_arm(ctl_src_t src, bool arm);
ctl_result_t  control_estop(void);
ctl_result_t  control_clear(uint32_t mask);
ctl_result_t  control_twist(ctl_src_t src, int16_t vx_mm_s, int16_t wz_mrad_s, uint16_t accel);
ctl_result_t  control_wheels(ctl_src_t src, const int16_t rpm_x10[4]);
ctl_result_t  control_duty(ctl_src_t src, const int16_t duty[4]);
ctl_result_t  control_set_owner(ctl_src_t owner);
bool          control_is_armed(void);
void          control_snapshot(ctl_snap_t *out);

/** Bring-up commands (drvspeed, cantx, selftest, ...) talk to the drivers directly. While bypassed the control
 *  task sends nothing on CAN. Only allowed while DISARMED and not stopping. @return false if refused. */
bool control_bypass(bool on);

#endif /* ELENA_CONTROL_TASK_H */

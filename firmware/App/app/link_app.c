/**
 * @file    link_app.c
 * @brief   SPI link <-> L5 control task. Telemetry is copied from the control task's 10 ms snapshot plus the
 *          newest IMU sample, so building a response takes a few microseconds.
 */
#include "link_app.h"
#include <string.h>
#include "bsp_time.h"
#include "imu_task.h"
#include "control_task.h"

void link_app_snapshot(sp_telemetry_t *t)
{
    ctl_snap_t s;
    control_snapshot(&s);
    memset(t, 0, sizeof(*t));
    t->state      = s.state;
    t->faults     = s.faults;
    t->drv_online = s.drv_online;
    t->time_us    = time_us();
    for (int i = 0; i < 4; i++) {
        t->wheel_spd[i] = s.wheel_spd[i];
        t->wheel_pos[i] = s.wheel_pos[i];
        t->motor_i[i]   = s.motor_i[i];
    }
    t->vbus = s.vbus;
    icm_sample_t imu;
    if (imu_latest(&imu)) {
        for (int i = 0; i < 3; i++) { t->acc[i] = imu.acc[i]; t->gyr[i] = imu.gyr[i]; }
        t->imu_temp = (int16_t)(((int32_t)imu.temp * 10000) / 13248 + 2500);   /* 0.01 deg C */
    }
}

static sp_ack_t ack(ctl_result_t r) { return r == CTL_OK ? SP_ACK_OK : SP_ACK_REFUSED; }

static sp_ack_t on_command(const sp_cmd_t *c)
{
    switch (c->type) {
    case SP_T_ESTOP:        return ack(control_estop());
    case SP_T_CLEAR_FAULTS: return ack(control_clear(c->u.clear.mask));
    case SP_T_ARM:          return control_arm(CTL_SRC_SPI, c->u.arm.arm != 0u) == ARM_OK ? SP_ACK_OK : SP_ACK_REFUSED;
    case SP_T_DRIVE_TWIST:  return ack(control_twist(CTL_SRC_SPI, c->u.twist.vx, c->u.twist.wz, c->u.twist.accel_max));
    case SP_T_WHEEL_SPEED:  return ack(control_wheels(CTL_SRC_SPI, c->u.wheels.w));
    case SP_T_WHEEL_DUTY:   return ack(control_duty(CTL_SRC_SPI, c->u.wheels.w));
    default:                return SP_ACK_REFUSED;
    }
}

const link_app_t link_app = {
    .fill_telemetry = link_app_snapshot,
    .on_command     = on_command,
    .is_armed       = control_is_armed,
};

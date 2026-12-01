/**
 * @file    link_app.c
 * @brief   L4 application side of the SPI link. See link_app.h.
 */
#include "link_app.h"
#include <string.h>
#include "config.h"
#include "bsp_reset.h"
#include "bsp_time.h"
#include "can_bus.h"
#include "unidrive.h"
#include "imu_task.h"
#include "params.h"

static volatile bool wdt_latched;     /* set at boot if the IWDG caused the reset, cleared by CLEAR_FAULTS */
static bool          wdt_init_done;

static void latch_init(void)
{
    if (!wdt_init_done) {
        wdt_init_done = true;
        wdt_latched = (reset_cause() == RESET_IWDG);
    }
}

uint32_t link_app_faults(void)
{
    latch_init();
    uint32_t f = 0;
    icm_sample_t s;
    if (!imu_latest(&s)) f |= FLT_IMU_FAIL;
    for (uint8_t n = 1; n <= UD_NODES; n++) {
        if (!(CFG_DRV_EXPECTED_MASK & (1u << (n - 1u)))) continue;
        ud_node_t d;
        if (!unidrive_get(n, &d) || !d.online) {
            f |= FLT_DRV_OFFLINE(n);
        } else if (d.have_status && (d.status.state == UD_ST_FAULT || d.status.state == UD_ST_ESTOP ||
                                     d.status.faults != 0u)) {
            f |= FLT_DRV_FAULT(n);
        }
    }
    can_status_t cs;
    can_bus_get_status(&cs);
    if (cs.bus_off)       f |= FLT_CAN_BUS_OFF;
    if (cs.error_passive) f |= FLT_CAN_ERR_PASSIVE;
    if (wdt_latched)      f |= FLT_WDT_RESET;
    if (params_invalid()) f |= FLT_PARAM_INVALID;
    return f;
}

void link_app_clear_latched(void)
{
    latch_init();
    wdt_latched = false;
}

void link_app_snapshot(sp_telemetry_t *t)
{
    memset(t, 0, sizeof(*t));
    t->state   = SP_ST_DISARMED;          /* L4: never armed */
    t->faults  = link_app_faults();
    t->time_us = time_us();

    icm_sample_t s;
    if (imu_latest(&s)) {
        for (int i = 0; i < 3; i++) { t->acc[i] = s.acc[i]; t->gyr[i] = s.gyr[i]; }
        /* 0.01 deg C: raw / 132.48 + 25 */
        t->imu_temp = (int16_t)(((int32_t)s.temp * 10000) / 13248 + 2500);
    }

    uint16_t vbus = 0;
    for (uint8_t n = 1; n <= UD_NODES; n++) {
        ud_node_t d;
        if (!unidrive_get(n, &d)) continue;
        if (d.online) t->drv_online |= (uint8_t)(1u << (n - 1u));
        if (d.have_fb) {
            t->wheel_spd[n - 1u] = d.fb.speed;
            int32_t cur = d.fb.current < 0 ? -(int32_t)d.fb.current : d.fb.current;   /* 10 mA */
            cur /= 10;                                                                  /* 0.1 A */
            t->motor_i[n - 1u] = (uint8_t)(cur > 255 ? 255 : cur);
        }
        t->wheel_pos[n - 1u] = d.enc_pos;
        if (vbus == 0u && d.online && d.have_status) vbus = d.status.vbus;   /* first online driver */
    }
    t->vbus = vbus;
}

static sp_ack_t on_command(const sp_cmd_t *c)
{
    switch (c->type) {
    case SP_T_ESTOP:
        /* Broadcast (node 0). Works in every state, also at L4. */
        return unidrive_send_control(UD_CTL_ESTOP, 0) ? SP_ACK_OK : SP_ACK_REFUSED;
    case SP_T_CLEAR_FAULTS:
        link_app_clear_latched();
        return unidrive_send_control(UD_CTL_CLEAR, 0) ? SP_ACK_OK : SP_ACK_REFUSED;
    case SP_T_ARM:
    case SP_T_DRIVE_TWIST:
    case SP_T_WHEEL_SPEED:
    case SP_T_WHEEL_DUTY:
    default:
        return SP_ACK_REFUSED;    /* motion arrives with the L5 control task */
    }
}

static bool is_armed(void) { return false; }

const link_app_t link_app = {
    .fill_telemetry = link_app_snapshot,
    .on_command     = on_command,
    .is_armed       = is_armed,
};

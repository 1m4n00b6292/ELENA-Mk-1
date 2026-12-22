/**
 * @file    control_task.c
 * @brief   L5 control task, see control_task.h.
 */
#include "control_task.h"
#include <math.h>
#include <string.h>
#include "FreeRTOS.h"
#include "task.h"
#include "semphr.h"
#include "bsp.h"
#include "bsp_reset.h"
#include "config.h"
#include "can_bus.h"
#include "unidrive.h"
#include "imu_task.h"
#include "icm42688.h"
#include "params.h"
#include "spi_link.h"

#define PRIO_CONTROL   (tskIDLE_PRIORITY + 5)
#define STACK_CONTROL  512u
#define UD_ALL_NODES   0x0Fu

static ctl_t             ctl;
static SemaphoreHandle_t lock;
static ctl_snap_t        snap;
static volatile uint32_t alive;
static volatile bool     bypass;
static bool              started;

static void load_params(ctl_params_t *p)
{
    p->track_mm        = param_get(P_TRACK_WIDTH_MM);
    p->wheel_diam_mm   = param_get(P_WHEEL_DIAM_MM);
    p->max_rpm         = param_get(P_MAX_WHEEL_RPM);
    p->accel_max       = param_get(P_ACCEL_MAX);
    p->cmd_stale_ms    = param_get(P_CMD_STALE_MS);
    p->host_timeout_ms = param_get(P_HOST_TIMEOUT_MS);
    p->drv_offline_ms  = param_get(P_DRV_OFFLINE_MS);
    p->vbus_low_v      = param_get(P_VBUS_LOW_V);
    p->vbus_high_v     = param_get(P_VBUS_HIGH_V);
    p->ocp_a           = param_get(P_OCP_A);
    p->ocp_time_ms     = param_get(P_OCP_TIME_MS);
    p->otp_drv_c       = param_get(P_OTP_DRV_C);
    p->otp_mot_c       = param_get(P_OTP_MOT_C);
    p->tilt_max_deg    = param_get(P_TILT_MAX_DEG);
    p->tilt_time_ms    = param_get(P_TILT_TIME_MS);
    p->invert_mask     = (uint8_t)param_get(P_WHEEL_INVERT);
}

static void gather(ctl_in_t *in, ctl_snap_t *s)
{
    memset(in, 0, sizeof(*in));
    in->now_ms = time_ms();
    in->expected_mask = (uint8_t)param_get(P_DRV_FITTED);
    s->drv_online = 0;
    s->vbus = 0;
    in->t_drv_max_c = in->t_mot_max_c = CTL_T_NONE;
    for (uint8_t n = 1; n <= UD_NODES; n++) {
        ud_node_t d;
        const unsigned i = n - 1u;
        in->fb_age_ms[i] = UINT32_MAX;
        if (!unidrive_get(n, &d)) { continue; }
        in->fb_age_ms[i] = d.fb_age_ms;
        if (d.online) { s->drv_online |= (uint8_t)(1u << i); }
        if (d.have_status && d.status_age_ms < 1000u &&
            (d.status.state == UD_ST_FAULT || d.status.state == UD_ST_ESTOP || d.status.faults != 0u)) {
            in->drv_fault_mask |= (uint8_t)(1u << i);
        }
        if ((in->expected_mask & (1u << i)) && d.online) {      /* protection inputs, fitted drivers only */
            if (d.have_status && d.status_age_ms < 500u) {
                if (!in->vbus_valid) {
                    in->vbus_valid = true;
                    in->vbus_v = (float)d.status.vbus * 0.01f;
                    s->vbus = d.status.vbus;
                }
                in->t_drv_max_c = fmaxf(in->t_drv_max_c, (float)d.status.t_drv);
                in->t_mot_max_c = fmaxf(in->t_mot_max_c, (float)d.status.t_mot);   /* UD_T_MOT_NONE is the lowest value */
            }
            if (d.have_fb && d.fb_age_ms < 100u) {
                in->i_max_a = fmaxf(in->i_max_a, fabsf((float)d.fb.current * 0.01f));
            }
        }
        s->wheel_spd[i] = d.have_fb ? d.fb.speed : 0;
        int32_t cur = d.fb.current < 0 ? -(int32_t)d.fb.current : d.fb.current;   /* 10 mA */
        cur /= 10;                                                                  /* 0.1 A */
        s->motor_i[i] = d.have_fb ? (uint8_t)(cur > 255 ? 255 : cur) : 0u;
        s->wheel_pos[i] = d.enc_pos;
    }
    s->i_max_a = in->i_max_a;
    s->t_drv_max_c = in->t_drv_max_c;
    s->t_mot_max_c = in->t_mot_max_c;
    icm_sample_t imu;
    if (imu_latest(&imu)) {
        const float k = 1.0f / icm42688_acc_lsb_per_g();
        in->imu_valid = true;
        for (int i = 0; i < 3; i++) { in->acc_g[i] = (float)imu.acc[i] * k; }
    }
    can_status_t cs;
    can_bus_get_status(&cs);
    in->can_bus_off = cs.bus_off;
    in->can_err_passive = cs.error_passive;
    in->host_check = (CFG_HOST_WDT_ENABLE != 0) && ctl.owner == CTL_SRC_SPI;
    in->host_age_ms = spi_link_ms_since_valid();
    spi_link_stats_t ls;
    spi_link_get_stats(&ls);
    in->spi_bad_total = ls.bad_crc + ls.short_xfers;
    in->params_invalid = params_invalid();
    in->wdt_reset = reset_cause() == RESET_IWDG;
}

static void send(const ctl_out_t *o)
{
    if (o->can_ctl & CTL_CAN_ESTOP)   { (void)unidrive_send_control(UD_CTL_ESTOP, 0); }
    if (o->can_recover)               { can_bus_recover(); }
    if (bypass) { return; }
    if (o->can_ctl & CTL_CAN_CLEAR)   { (void)unidrive_send_control(UD_CTL_CLEAR, 0); }
    if (o->can_ctl & CTL_CAN_DISABLE) { (void)unidrive_send_control(UD_CTL_DISABLE, 0); }
    const bool enable = (o->can_ctl & CTL_CAN_ENABLE) != 0u;
    if (enable && o->fitted == UD_ALL_NODES) { (void)unidrive_send_control(UD_CTL_ENABLE, 0); }
    for (uint8_t n = 1; n <= UD_NODES; n++) {
        if (!(o->fitted & (1u << (n - 1u)))) { continue; }
        if (enable && o->fitted != UD_ALL_NODES) { (void)unidrive_send_control(UD_CTL_ENABLE, n); }   /* test mode */
        (void)unidrive_send_speed(n, (ud_mode_t)o->mode, o->setpoint[n - 1u], o->drv_accel_rpm_s, 0);
    }
}

static void control_task(void *arg)
{
    (void)arg;
    TickType_t last = xTaskGetTickCount();
    ctl_in_t in;
    ctl_out_t out;
    ctl_snap_t s;
    memset(&s, 0, sizeof(s));
    for (;;) {
        vTaskDelayUntil(&last, pdMS_TO_TICKS(CTL_PERIOD_MS));
        const uint32_t t0 = time_us();
        ctl_params_t p;
        load_params(&p);
        gather(&in, &s);
        xSemaphoreTake(lock, portMAX_DELAY);
        ctl_set_params(&ctl, &p);
        ctl_step(&ctl, &in, &out);
        s.owner = ctl.owner;
        xSemaphoreGive(lock);
        send(&out);

        s.state = out.state;
        s.faults = out.faults;
        s.mode = out.mode;
        s.drv_fitted = out.fitted;
        memcpy(s.setpoint, out.setpoint, sizeof(s.setpoint));
        s.tilt_deg = out.tilt_deg;
        s.vx_mm_s = out.vx_mm_s;
        s.wz_rad_s = out.wz_rad_s;
        const uint32_t dt = time_us() - t0;
        if (dt > s.step_us_max) { s.step_us_max = dt; }
        taskENTER_CRITICAL();
        snap = s;
        taskEXIT_CRITICAL();
        alive++;
    }
}

void control_start(void)
{
    ctl_params_t p;
    load_params(&p);
    ctl_init(&ctl, &p);
    lock = xSemaphoreCreateMutex();
    configASSERT(lock);
    BaseType_t ok = xTaskCreate(control_task, "ctrl", STACK_CONTROL, NULL, PRIO_CONTROL, NULL);
    configASSERT(ok == pdPASS);
    started = true;
}

bool control_running(void) { return started; }
uint32_t control_alive(void) { return alive; }

#define LOCKED(expr) do { xSemaphoreTake(lock, portMAX_DELAY); r = (expr); xSemaphoreGive(lock); } while (0)

ctl_arm_why_t control_arm(ctl_src_t src, bool arm)
{
    if (!started) { return ARM_STATE; }
    if (arm && bypass) { return ARM_STATE; }
    ctl_arm_why_t r;
    LOCKED(ctl_cmd_arm(&ctl, src, arm));
    return r;
}

ctl_result_t control_estop(void)
{
    /* Do not wait for the next step: the CAN e-stop goes out now, the state follows within 10 ms. */
    (void)unidrive_send_control(UD_CTL_ESTOP, 0);
    if (!started) { return CTL_OK; }
    ctl_result_t r;
    LOCKED(ctl_cmd_estop(&ctl));
    return r;
}

ctl_result_t control_clear(uint32_t mask)
{
    if (!started) { return CTL_REFUSED; }
    ctl_result_t r;
    LOCKED(ctl_cmd_clear(&ctl, mask));
    return r;
}

ctl_result_t control_twist(ctl_src_t src, int16_t vx, int16_t wz, uint16_t accel)
{
    if (!started) { return CTL_REFUSED; }
    ctl_result_t r;
    LOCKED(ctl_cmd_twist(&ctl, src, time_ms(), vx, wz, accel));
    return r;
}

ctl_result_t control_wheels(ctl_src_t src, const int16_t rpm_x10[4])
{
    if (!started) { return CTL_REFUSED; }
    ctl_result_t r;
    LOCKED(ctl_cmd_wheels(&ctl, src, time_ms(), rpm_x10));
    return r;
}

ctl_result_t control_duty(ctl_src_t src, const int16_t duty[4])
{
    if (!started) { return CTL_REFUSED; }
    ctl_result_t r;
    LOCKED(ctl_cmd_duty(&ctl, src, time_ms(), duty));
    return r;
}

ctl_result_t control_set_owner(ctl_src_t owner)
{
    if (!started) { return CTL_REFUSED; }
    ctl_result_t r;
    LOCKED(ctl_set_owner(&ctl, owner));
    return r;
}

bool control_is_armed(void)
{
    if (!started) { return false; }
    taskENTER_CRITICAL();
    const bool a = snap.state == CTL_ST_ARMED;
    taskEXIT_CRITICAL();
    return a;
}

void control_snapshot(ctl_snap_t *out)
{
    taskENTER_CRITICAL();
    *out = snap;
    taskEXIT_CRITICAL();
}

bool control_bypass(bool on)
{
    if (!on) { bypass = false; return true; }
    if (!started) { return true; }
    bool ok;
    xSemaphoreTake(lock, portMAX_DELAY);
    ok = ctl.state != CTL_ST_ARMED && !ctl.stopping;
    if (ok) { bypass = true; }
    xSemaphoreGive(lock);
    return ok;
}

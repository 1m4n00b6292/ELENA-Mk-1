/**
 * @file    ctl_core.c
 * @brief   L5 control core, see ctl_core.h and docs/control_math.html.
 */
#include "ctl_core.h"
#include <math.h>
#include <string.h>

#define PI_F            3.14159265f
#define BOOT_GRACE_MS   1000u   /* drivers and IMU get this long after boot before OFFLINE / IMU_FAIL count */
#define CLEAR_GRACE_MS  300u    /* after CLEAR_FAULTS: driver STATUS comes at 10 Hz, wait for a fresh one */
#define ADDED_GRACE_MS  300u    /* a driver just added to the fitted set gets this long to answer */
#define ALL_FITTED      0x0Fu
#define VBUS_DEBOUNCE_MS 100u
#define OTP_DEBOUNCE_MS 500u    /* STATUS comes at 10 Hz: ignore a single odd reading */
#define TILT_TAU_MS     100.0f  /* low-pass on the tilt angle */
#define SPI_BURST_LIMIT 10u     /* bad frames per 1 s window */
#define STOP_EPS_RPM    0.5f

/* Which bits latch (stay until CLEAR_FAULTS) and which follow their cause */
#define LATCH_MASK  (F_HOST_TIMEOUT | F_IMU_FAIL | F_DRV_OFFLINE_ALL | F_DRV_FAULT_ALL | F_CAN_BUS_OFF | \
                     F_ESTOP | F_VBUS_LOW | F_VBUS_HIGH | F_TILT | F_WDT_RESET | \
                     F_OVERCURRENT | F_DRV_OVERTEMP | F_MOTOR_OVERTEMP)
/* Reactions */
#define BRAKE_MASK  (F_DRV_OFFLINE_ALL | F_DRV_FAULT_ALL | F_VBUS_HIGH | F_TILT | F_CAN_BUS_OFF | F_OVERCURRENT)
#define RAMPF_MASK  (F_VBUS_LOW | F_DRV_OVERTEMP | F_MOTOR_OVERTEMP)   /* ramp to zero, then FAULT (brake hold) */
#define FAULT_MASK  (BRAKE_MASK | RAMPF_MASK)     /* any of these puts the state machine in FAULT */
#define ARM_BLOCK   (LATCH_MASK & ~F_IMU_FAIL)    /* IMU_FAIL is a warning only */

/* ------------------------------------------------------------------ math */
static inline float rpm_per_mm_s(const ctl_params_t *p) { return 60.0f / (PI_F * p->wheel_diam_mm); }

void ctl_twist_to_rpm(const ctl_params_t *p, float vx, float wz, float *rpm_l, float *rpm_r)
{
    const float half_w = 0.5f * p->track_mm;
    float l = (vx - wz * half_w) * rpm_per_mm_s(p);
    float r = (vx + wz * half_w) * rpm_per_mm_s(p);
    const float m = fmaxf(fabsf(l), fabsf(r));
    if (m > p->max_rpm && m > 0.0f) {          /* scale both: keeps the curvature (turn radius) */
        const float k = p->max_rpm / m;
        l *= k;
        r *= k;
    }
    *rpm_l = l;
    *rpm_r = r;
}

void ctl_rpm_to_twist(const ctl_params_t *p, float rpm_l, float rpm_r, float *vx, float *wz)
{
    const float vl = rpm_l / rpm_per_mm_s(p);
    const float vr = rpm_r / rpm_per_mm_s(p);
    *vx = 0.5f * (vl + vr);
    *wz = (vr - vl) / p->track_mm;
}

float ctl_slew(float x, float target, float step)
{
    if (target > x + step) { return x + step; }
    if (target < x - step) { return x - step; }
    return target;
}

float ctl_tilt_deg(const float a[3])
{
    const float h = sqrtf(a[0] * a[0] + a[1] * a[1]);
    return atan2f(h, a[2]) * (180.0f / PI_F);
}

/* ------------------------------------------------------------------ setup */
void ctl_init(ctl_t *c, const ctl_params_t *p)
{
    memset(c, 0, sizeof(*c));
    c->p = *p;
    c->state = CTL_ST_BOOT;
    c->owner = CTL_SRC_SPI;
    c->first = true;
    c->fitted = ALL_FITTED;
}

void ctl_set_params(ctl_t *c, const ctl_params_t *p) { c->p = *p; }

static void zero_motion(ctl_t *c)
{
    c->dm = DM_IDLE;
    c->vx = c->wz = c->tgt_vx = c->tgt_wz = 0.0f;
    for (unsigned i = 0; i < CTL_WHEELS; i++) { c->rpm[i] = c->tgt_rpm[i] = 0.0f; c->tgt_duty[i] = 0; }
    c->stopping = false;
}

/* ------------------------------------------------------------------ fault detection */
static bool is_fitted(const ctl_t *c, unsigned i) { return (c->fitted & (1u << i)) != 0u; }

bool ctl_can_twist(uint8_t fitted) { return (fitted & 0x05u) != 0u && (fitted & 0x0Au) != 0u; }

/* The fitted set changes only at standstill, so no driver loses its commands while its wheel turns. */
static void update_fitted(ctl_t *c, uint8_t mask, uint32_t now)
{
    mask &= ALL_FITTED;
    if (c->state == CTL_ST_ARMED || c->stopping || mask == c->fitted) { return; }
    c->added = mask & (uint8_t)~c->fitted;
    c->added_until = now + ADDED_GRACE_MS;
    c->fitted = mask;
}

/* true once @p cond has held continuously for @p ms */
static bool persists(bool *on, uint32_t *since, bool cond, uint32_t now, uint32_t ms)
{
    if (!cond) { *on = false; return false; }
    if (!*on) { *on = true; *since = now; }
    return (now - *since) >= ms;
}

static uint32_t detect(ctl_t *c, const ctl_in_t *in, uint32_t dt)
{
    uint32_t a = 0;
    const uint32_t now = in->now_ms;
    const bool booted = (now - c->boot_ms) >= BOOT_GRACE_MS;

    if (in->host_check && in->host_age_ms != UINT32_MAX && in->host_age_ms > (uint32_t)c->p.host_timeout_ms) {
        a |= F_HOST_TIMEOUT;
    }

    /* SPI_CRC_BURST: more than 10 bad frames in a 1 s window; clears after a clean window */
    const uint32_t bad = in->spi_bad_total - c->spi_win_bad0;
    if (bad > SPI_BURST_LIMIT) { c->spi_burst = true; }
    if (now - c->spi_win_start >= 1000u) {
        if (bad == 0u) { c->spi_burst = false; }
        c->spi_win_start = now;
        c->spi_win_bad0 = in->spi_bad_total;
    }
    if (c->spi_burst) { a |= F_SPI_CRC_BURST; }

    if (!in->imu_valid && booted) { a |= F_IMU_FAIL; }

    c->drv_wait = false;
    for (uint8_t n = 1; n <= CTL_WHEELS; n++) {
        if (!is_fitted(c, n - 1u)) { continue; }
        if (booted && in->fb_age_ms[n - 1u] > (uint32_t)c->p.drv_offline_ms) {
            if ((c->added & (1u << (n - 1u))) && (int32_t)(now - c->added_until) < 0) { c->drv_wait = true; }
            else { a |= F_DRV_OFFLINE(n); }
        }
        if ((int32_t)(now - c->drv_grace_until) >= 0 && (in->drv_fault_mask & (1u << (n - 1u)))) {
            a |= F_DRV_FAULT(n);
        }
    }

    if (in->can_bus_off && (int32_t)(now - c->drv_grace_until) >= 0) { a |= F_CAN_BUS_OFF; }
    if (in->can_err_passive) { a |= F_CAN_ERR_PASSIVE; }

    if (in->vbus_valid) {
        if (persists(&c->vlow_on, &c->vlow_since, in->vbus_v < c->p.vbus_low_v, now, VBUS_DEBOUNCE_MS)) {
            a |= F_VBUS_LOW;
        }
        if (persists(&c->vhigh_on, &c->vhigh_since, c->p.vbus_high_v > 0.0f && in->vbus_v > c->p.vbus_high_v, now, VBUS_DEBOUNCE_MS)) {
            a |= F_VBUS_HIGH;
        }
    } else {
        c->vlow_on = c->vhigh_on = false;
    }

    if (persists(&c->oc_on, &c->oc_since, c->p.ocp_a > 0.0f && in->i_max_a > c->p.ocp_a, now, (uint32_t)c->p.ocp_time_ms)) {
        a |= F_OVERCURRENT;
    }
    if (persists(&c->tdrv_on, &c->tdrv_since, c->p.otp_drv_c > 0.0f && in->t_drv_max_c > c->p.otp_drv_c, now, OTP_DEBOUNCE_MS)) {
        a |= F_DRV_OVERTEMP;
    }
    if (persists(&c->tmot_on, &c->tmot_since, c->p.otp_mot_c > 0.0f && in->t_mot_max_c > c->p.otp_mot_c, now, OTP_DEBOUNCE_MS)) {
        a |= F_MOTOR_OVERTEMP;
    }

    if (in->imu_valid) {
        const float t = ctl_tilt_deg(in->acc_g);
        if (!c->tilt_init) { c->tilt_lpf = t; c->tilt_init = true; }
        else {
            const float alpha = (float)dt / (TILT_TAU_MS + (float)dt);
            c->tilt_lpf += alpha * (t - c->tilt_lpf);
        }
        if (persists(&c->tilt_on, &c->tilt_since, c->tilt_lpf > c->p.tilt_max_deg, now, (uint32_t)c->p.tilt_time_ms)) {
            a |= F_TILT;
        }
    } else {
        c->tilt_on = false;
    }

    if (in->params_invalid) { a |= F_PARAM_INVALID; }
    return a;
}

/* ------------------------------------------------------------------ motion */
static float accel_of(const ctl_t *c) { return c->tgt_accel > 0.0f ? c->tgt_accel : c->p.accel_max; }

/* Mean of one side's two wheels, counting only fitted ones (0 if none). */
static float side_rpm(const ctl_t *c, unsigned front, unsigned rear)
{
    if (!is_fitted(c, front)) { return is_fitted(c, rear) ? c->rpm[rear] : 0.0f; }
    if (!is_fitted(c, rear))  { return c->rpm[front]; }
    return 0.5f * (c->rpm[front] + c->rpm[rear]);
}

/* One ramp step toward the current target (or toward zero when @p to_zero). Fills rpm[] (left/right
 * sign convention: + = robot forward). @return true when everything has reached zero. */
static bool ramp(ctl_t *c, float dt_s, bool to_zero)
{
    const float a = accel_of(c);
    if (c->dm == DM_WHEEL) {
        const float step = a * rpm_per_mm_s(&c->p) * dt_s;
        bool zero = true;
        for (unsigned i = 0; i < CTL_WHEELS; i++) {
            c->rpm[i] = ctl_slew(c->rpm[i], to_zero ? 0.0f : c->tgt_rpm[i], step);
            if (fabsf(c->rpm[i]) > STOP_EPS_RPM) { zero = false; }
        }
        /* keep the twist state in step so a switch back to DRIVE_TWIST does not jump */
        ctl_rpm_to_twist(&c->p, side_rpm(c, 0, 2), side_rpm(c, 1, 3), &c->vx, &c->wz);
        return zero;
    }
    /* twist path (DM_TWIST and DM_IDLE). Linear accel a; angular accel such that each side sees at most a. */
    const float alpha = 2.0f * a / c->p.track_mm;
    c->vx = ctl_slew(c->vx, to_zero ? 0.0f : c->tgt_vx, a * dt_s);
    c->wz = ctl_slew(c->wz, to_zero ? 0.0f : c->tgt_wz, alpha * dt_s);
    float l, r;
    ctl_twist_to_rpm(&c->p, c->vx, c->wz, &l, &r);
    c->rpm[0] = c->rpm[2] = l;
    c->rpm[1] = c->rpm[3] = r;
    return fabsf(l) <= STOP_EPS_RPM && fabsf(r) <= STOP_EPS_RPM && c->vx == 0.0f && c->wz == 0.0f;
}

static int16_t to_i16(float v)
{
    if (v > 32767.0f) { return 32767; }
    if (v < -32767.0f) { return -32767; }
    return (int16_t)(v + (v < 0 ? -0.5f : 0.5f));
}

static void output_speed(const ctl_t *c, ctl_out_t *o)
{
    o->mode = CTL_MODE_SPEED;
    for (unsigned i = 0; i < CTL_WHEELS; i++) {
        if (!is_fitted(c, i)) { continue; }     /* setpoint stays 0 */
        float r = c->rpm[i];
        if (c->p.invert_mask & (1u << i)) { r = -r; }
        o->setpoint[i] = to_i16(r * 10.0f);
    }
}

/* ------------------------------------------------------------------ step */
void ctl_step(ctl_t *c, const ctl_in_t *in, ctl_out_t *o)
{
    memset(o, 0, sizeof(*o));
    uint32_t dt = CTL_PERIOD_MS;
    if (c->first) {
        c->first = false;
        c->fitted = in->expected_mask & ALL_FITTED;
        c->boot_ms = in->now_ms;
        c->spi_win_start = in->now_ms;
        c->spi_win_bad0 = in->spi_bad_total;
        c->drv_grace_until = in->now_ms;
        if (in->wdt_reset) { c->latched |= F_WDT_RESET; }
        c->state = CTL_ST_DISARMED;
        c->pend_can |= CTL_CAN_DISABLE;        /* start from a known driver state */
    } else {
        dt = in->now_ms - c->now_ms;
        if (dt == 0u || dt > 100u) { dt = CTL_PERIOD_MS; }
    }
    c->now_ms = in->now_ms;
    const float dt_s = (float)dt * 0.001f;

    update_fitted(c, in->expected_mask, in->now_ms);

    /* --- faults --- */
    c->active = detect(c, in, dt);
    c->latched |= c->active & LATCH_MASK;
    c->live = c->active & ~LATCH_MASK;          /* CMD_STALE is added below */

    /* --- state changes forced by faults --- */
    if (c->latched & F_ESTOP) {
        c->state = CTL_ST_ESTOP;
    } else if (c->latched & FAULT_MASK) {
        if (c->state != CTL_ST_FAULT) {
            c->stopping = (c->state == CTL_ST_ARMED) && !(c->latched & BRAKE_MASK);
            c->state = CTL_ST_FAULT;
        }
    } else if ((c->latched & F_HOST_TIMEOUT) && c->state == CTL_ST_ARMED) {
        c->state = CTL_ST_DISARMED;
        c->stopping = true;                     /* ramp to zero, then disable */
    }

    /* --- motion --- */
    o->drv_accel_rpm_s = (uint16_t)fminf(65535.0f, 2.5f * accel_of(c) * rpm_per_mm_s(&c->p));
    switch (c->state) {
    case CTL_ST_ARMED: {
        const bool stale = c->dm != DM_IDLE && (in->now_ms - c->last_cmd_ms) > (uint32_t)c->p.cmd_stale_ms;
        if (stale) { c->live |= F_CMD_STALE; }
        if (c->dm == DM_DUTY) {
            o->mode = CTL_MODE_DUTY;
            for (unsigned i = 0; i < CTL_WHEELS; i++) {
                if (!is_fitted(c, i)) { continue; }
                int16_t d = stale ? 0 : c->tgt_duty[i];
                if (c->p.invert_mask & (1u << i)) { d = (int16_t)-d; }
                o->setpoint[i] = d;
            }
        } else {
            (void)ramp(c, dt_s, stale);
            output_speed(c, o);
        }
        break;
    }
    case CTL_ST_DISARMED:
        if (c->stopping) {
            if (ramp(c, dt_s, true)) {
                zero_motion(c);
                c->pend_can |= CTL_CAN_DISABLE;
                o->mode = CTL_MODE_COAST;
            } else {
                output_speed(c, o);
            }
        } else {
            o->mode = CTL_MODE_COAST;
        }
        break;
    case CTL_ST_FAULT:
        if (c->stopping && !(c->latched & BRAKE_MASK)) {
            if (ramp(c, dt_s, true)) { zero_motion(c); o->mode = CTL_MODE_BRAKE; }
            else                     { output_speed(c, o); }
        } else {
            zero_motion(c);
            o->mode = CTL_MODE_BRAKE;
        }
        break;
    case CTL_ST_ESTOP:
    default:
        zero_motion(c);
        o->mode = CTL_MODE_BRAKE;
        break;
    }

    o->state = c->state;
    o->faults = c->latched | c->live;
    o->fitted = c->fitted;
    o->can_ctl = c->pend_can;
    o->can_recover = c->pend_recover;
    c->pend_can = 0;
    c->pend_recover = false;
    o->tilt_deg = c->tilt_lpf;
    o->vx_mm_s = c->vx;
    o->wz_rad_s = c->wz;
}

/* ------------------------------------------------------------------ commands */
ctl_arm_why_t ctl_cmd_arm(ctl_t *c, ctl_src_t src, bool arm)
{
    if (!arm) {                                 /* disarm: always allowed, from either link */
        if (c->state == CTL_ST_ARMED) {
            c->state = CTL_ST_DISARMED;
            c->stopping = true;
        }
        return ARM_OK;
    }
    if (src != c->owner)                         { return ARM_NOT_OWNER; }
    if (c->state == CTL_ST_ARMED)                { return ARM_OK; }
    if (c->state != CTL_ST_DISARMED)             { return ARM_STATE; }
    if (c->fitted == 0u)                         { return ARM_NO_DRIVERS; }
    if (c->latched & ARM_BLOCK)                  { return ARM_FAULTS; }
    if (c->active & F_PARAM_INVALID)             { return ARM_PARAMS; }
    if (c->drv_wait || (c->active & (F_DRV_OFFLINE_ALL | F_DRV_FAULT_ALL))) { return ARM_DRIVERS; }
    zero_motion(c);
    c->state = CTL_ST_ARMED;
    c->pend_can |= CTL_CAN_ENABLE;
    c->pend_can &= (uint8_t)~CTL_CAN_DISABLE;
    return ARM_OK;
}

ctl_result_t ctl_cmd_estop(ctl_t *c)
{
    c->latched |= F_ESTOP;
    c->state = CTL_ST_ESTOP;
    c->pend_can |= CTL_CAN_ESTOP;
    zero_motion(c);
    return CTL_OK;
}

ctl_result_t ctl_cmd_clear(ctl_t *c, uint32_t mask)
{
    const uint32_t m = mask & c->latched;
    uint32_t clr = m & ~c->active;               /* cause gone */
    clr |= m & (F_ESTOP | F_WDT_RESET | F_DRV_FAULT_ALL | F_CAN_BUS_OFF);   /* cleared by acting on them */
    if (m & (F_DRV_FAULT_ALL | F_ESTOP | F_CAN_BUS_OFF)) {
        c->pend_can |= CTL_CAN_CLEAR;
        c->drv_grace_until = c->now_ms + CLEAR_GRACE_MS;
    }
    if (m & F_CAN_BUS_OFF) { c->pend_recover = true; }
    c->latched &= ~clr;
    if ((c->state == CTL_ST_FAULT || c->state == CTL_ST_ESTOP) && !(c->latched & (FAULT_MASK | F_ESTOP))) {
        zero_motion(c);
        c->state = CTL_ST_DISARMED;
        c->pend_can |= CTL_CAN_DISABLE;
    }
    return CTL_OK;
}

static bool may_drive(const ctl_t *c, ctl_src_t src) { return src == c->owner && c->state == CTL_ST_ARMED; }

ctl_result_t ctl_cmd_twist(ctl_t *c, ctl_src_t src, uint32_t now, int16_t vx, int16_t wz_mrad, uint16_t accel)
{
    if (!may_drive(c, src) || !ctl_can_twist(c->fitted)) { return CTL_REFUSED; }
    if (c->dm == DM_DUTY) { zero_motion(c); }
    c->dm = DM_TWIST;
    c->tgt_vx = (float)vx;
    c->tgt_wz = (float)wz_mrad * 0.001f;
    c->tgt_accel = (float)accel;
    c->last_cmd_ms = now;
    return CTL_OK;
}

ctl_result_t ctl_cmd_wheels(ctl_t *c, ctl_src_t src, uint32_t now, const int16_t rpm_x10[CTL_WHEELS])
{
    if (!may_drive(c, src)) { return CTL_REFUSED; }
    if (c->dm == DM_DUTY) { zero_motion(c); }
    c->dm = DM_WHEEL;
    c->tgt_accel = 0.0f;
    for (unsigned i = 0; i < CTL_WHEELS; i++) {
        c->tgt_rpm[i] = fmaxf(-c->p.max_rpm, fminf(c->p.max_rpm, (float)rpm_x10[i] * 0.1f));
    }
    c->last_cmd_ms = now;
    return CTL_OK;
}

ctl_result_t ctl_cmd_duty(ctl_t *c, ctl_src_t src, uint32_t now, const int16_t duty[CTL_WHEELS])
{
    if (!may_drive(c, src)) { return CTL_REFUSED; }
    zero_motion(c);
    c->dm = DM_DUTY;
    for (unsigned i = 0; i < CTL_WHEELS; i++) {
        c->tgt_duty[i] = duty[i] > 10000 ? 10000 : (duty[i] < -10000 ? -10000 : duty[i]);
    }
    c->last_cmd_ms = now;
    return CTL_OK;
}

ctl_result_t ctl_set_owner(ctl_t *c, ctl_src_t owner)
{
    if (c->state == CTL_ST_ARMED) { return CTL_REFUSED; }
    c->owner = owner;
    return CTL_OK;
}

/* ------------------------------------------------------------------ names */
const char *ctl_state_name(uint8_t st)
{
    static const char *const n[] = { "BOOT", "DISARMED", "ARMED", "ESTOP", "FAULT" };
    return st < 5u ? n[st] : "?";
}

const char *ctl_fault_name(unsigned bit)
{
    static const char *const n[F_COUNT] = {
        "HOST_TIMEOUT", "CMD_STALE", "SPI_CRC_BURST", "IMU_FAIL",
        "DRV1_OFFLINE", "DRV2_OFFLINE", "DRV3_OFFLINE", "DRV4_OFFLINE",
        "DRV1_FAULT", "DRV2_FAULT", "DRV3_FAULT", "DRV4_FAULT",
        "CAN_BUS_OFF", "CAN_ERR_PASSIVE", "ESTOP", "VBUS_LOW", "VBUS_HIGH", "TILT", "WDT_RESET", "PARAM_INVALID",
        "OVERCURRENT", "DRV_OVERTEMP", "MOTOR_OVERTEMP",
    };
    return bit < F_COUNT ? n[bit] : "?";
}

const char *ctl_arm_why_name(ctl_arm_why_t w)
{
    static const char *const n[] = { "ok", "this link does not own motion (see 'ctl')", "not DISARMED",
                                     "latched faults, CLEAR_FAULTS first", "a driver is offline or faulted",
                                     "parameters invalid, save them first",
                                     "no drivers selected (see 'drvset')" };
    return (unsigned)w < 7u ? n[w] : "?";
}

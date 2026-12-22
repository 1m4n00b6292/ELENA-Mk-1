/**
 * @file    ctl_core.h
 * @brief   L5 control core: skid-steer kinematics, acceleration ramps, tilt estimate, fault manager and the
 *          robot state machine. Pure C (no HAL, no RTOS), so tests/host runs it on a PC.
 *
 * The control task (App/app/control_task.c) calls ctl_step() every 10 ms with a snapshot of the hardware
 * (ctl_in_t) and sends what comes out (ctl_out_t) to the four UNIDRIVE drivers. Commands (ARM, DRIVE_TWIST,
 * ESTOP, ...) from the SPI link or the console go through the ctl_cmd_* functions, between steps.
 *
 * Speed control itself is NOT here: each UNIDRIVE closes its own wheel speed loop (PI on the encoder).
 * This layer turns a body twist into four wheel speed setpoints, limits how fast they may change, and decides
 * when the wheels are allowed to move at all. See docs/control_math.html for the equations.
 */
#ifndef ELENA_CTL_CORE_H
#define ELENA_CTL_CORE_H

#include <stdbool.h>
#include <stdint.h>

#define CTL_PERIOD_MS       10u
#define CTL_T_NONE          (-128.0f)
#define CTL_WHEELS          4u      /* 1 FL, 2 FR, 3 RL, 4 RR; left = 1,3 right = 2,4 */

/* STATE (frame spec) */
enum { CTL_ST_BOOT = 0, CTL_ST_DISARMED = 1, CTL_ST_ARMED = 2, CTL_ST_ESTOP = 3, CTL_ST_FAULT = 4 };

/* FAULTS bits (frame spec, "Fault handling and timeouts") */
#define F_HOST_TIMEOUT      (1u << 0)
#define F_CMD_STALE         (1u << 1)
#define F_SPI_CRC_BURST     (1u << 2)
#define F_IMU_FAIL          (1u << 3)
#define F_DRV_OFFLINE(n)    (1u << (4u + (n) - 1u))     /* n = 1..4 */
#define F_DRV_OFFLINE_ALL   (0xFu << 4)
#define F_DRV_FAULT(n)      (1u << (8u + (n) - 1u))
#define F_DRV_FAULT_ALL     (0xFu << 8)
#define F_CAN_BUS_OFF       (1u << 12)
#define F_CAN_ERR_PASSIVE   (1u << 13)
#define F_ESTOP             (1u << 14)
#define F_VBUS_LOW          (1u << 15)
#define F_VBUS_HIGH         (1u << 16)
#define F_TILT              (1u << 17)
#define F_WDT_RESET         (1u << 18)
#define F_PARAM_INVALID     (1u << 19)
#define F_OVERCURRENT       (1u << 20)
#define F_DRV_OVERTEMP      (1u << 21)
#define F_MOTOR_OVERTEMP    (1u << 22)
#define F_COUNT             23u

/* Who sends a command. Only the owner link may ARM and drive; ESTOP and CLEAR work from both. */
typedef enum { CTL_SRC_SPI = 0, CTL_SRC_UART = 1 } ctl_src_t;

typedef enum { CTL_OK = 0, CTL_REFUSED = 1 } ctl_result_t;

/* Why an ARM was refused (for the console) */
typedef enum {
    ARM_OK = 0, ARM_NOT_OWNER, ARM_STATE, ARM_FAULTS, ARM_DRIVERS, ARM_PARAMS, ARM_NO_DRIVERS,
} ctl_arm_why_t;

/* Driver output modes (= UNIDRIVE SPEED_CMD MODE) */
enum { CTL_MODE_COAST = 0, CTL_MODE_BRAKE = 1, CTL_MODE_SPEED = 2, CTL_MODE_DUTY = 3 };

/* CAN CONTROL broadcasts the task must send this tick (bit set = send). */
#define CTL_CAN_ESTOP       0x01u
#define CTL_CAN_CLEAR       0x02u
#define CTL_CAN_DISABLE     0x04u
#define CTL_CAN_ENABLE      0x08u

typedef struct {
    float   track_mm;           /* effective track width W */
    float   wheel_diam_mm;      /* D */
    float   max_rpm;
    float   accel_max;          /* mm/s^2 */
    float   cmd_stale_ms;
    float   host_timeout_ms;
    float   drv_offline_ms;
    float   vbus_low_v, vbus_high_v;    /* UVLO, OVP; 0 = off, like the limits below */
    float   ocp_a, ocp_time_ms;
    float   otp_drv_c, otp_mot_c;
    float   tilt_max_deg, tilt_time_ms;
    uint8_t invert_mask;        /* bit n-1: wheel n turns the other way (motor mounted mirrored) */
} ctl_params_t;

typedef struct {
    uint32_t now_ms;
    uint8_t  expected_mask;     /* fitted drivers, bit n-1 (parameter drv_fitted). Taken over only at standstill */
    uint32_t fb_age_ms[CTL_WHEELS];   /* since the last FEEDBACK, UINT32_MAX = never */
    uint8_t  drv_fault_mask;    /* driver STATUS says fault / e-stop or reports fault bits */
    bool     vbus_valid;
    float    vbus_v;            /* from a fitted driver */
    float    i_max_a;           /* highest motor current magnitude of the fitted drivers */
    float    t_drv_max_c;       /* hottest fitted driver / motor, CTL_T_NONE = no reading */
    float    t_mot_max_c;
    bool     imu_valid;
    float    acc_g[3];
    bool     can_bus_off, can_err_passive;
    bool     host_check;        /* HOST_TIMEOUT enabled (config switch and SPI owns motion) */
    uint32_t host_age_ms;       /* since the last valid SPI frame, UINT32_MAX = never */
    uint32_t spi_bad_total;     /* running count of bad / short SPI frames */
    bool     params_invalid;
    bool     wdt_reset;         /* last reset was the IWDG (only read at the first step) */
} ctl_in_t;

typedef struct {
    uint8_t  state;
    uint32_t faults;            /* as reported in TELEMETRY: latched + live */
    uint8_t  mode;              /* CTL_MODE_* for all four wheels */
    int16_t  setpoint[CTL_WHEELS];    /* 0.1 rpm (speed) or 0.01 % (duty), after invert */
    uint16_t drv_accel_rpm_s;   /* SPEED_CMD ACCEL_MAX: backup ramp in the driver */
    uint8_t  fitted;            /* drivers in use: SPEED_CMD and ENABLE go only to these */
    uint8_t  can_ctl;           /* CTL_CAN_* to send now */
    bool     can_recover;       /* ask the CAN driver to leave bus-off */
    float    tilt_deg;
    float    vx_mm_s, wz_rad_s; /* ramped twist being sent */
} ctl_out_t;

typedef struct {
    ctl_params_t p;
    uint8_t   state;
    ctl_src_t owner;
    uint32_t  latched;
    uint32_t  live;             /* self-clearing bits from the last step */
    uint32_t  active;           /* raw conditions from the last step */
    uint8_t   fitted;           /* drivers in use, frozen while ARMED or ramping down */
    uint8_t   added;            /* drivers added at the last change: they answer only after a SPEED_CMD, */
    uint32_t  added_until;      /* so OFFLINE is held back until then */
    bool      drv_wait;         /* an added driver has not answered yet: ARM refused */
    bool      stopping;         /* ramping down after DISARM / a ramp-type fault */
    /* motion request */
    enum { DM_IDLE = 0, DM_TWIST, DM_WHEEL, DM_DUTY } dm;
    float     tgt_vx, tgt_wz;   /* mm/s, rad/s */
    float     tgt_accel;        /* mm/s^2 for this command, 0 = parameter */
    float     tgt_rpm[CTL_WHEELS];
    int16_t   tgt_duty[CTL_WHEELS];
    uint32_t  last_cmd_ms;
    /* ramp state */
    float     vx, wz;
    float     rpm[CTL_WHEELS];
    /* fault manager state */
    float     tilt_lpf;
    bool      tilt_init;
    uint32_t  tilt_since, vlow_since, vhigh_since, oc_since, tdrv_since, tmot_since;
    bool      tilt_on, vlow_on, vhigh_on, oc_on, tdrv_on, tmot_on;      /* condition present, timing since *_since */
    uint32_t  drv_grace_until;  /* ignore driver fault reports until then (after CLEAR / ESTOP clear) */
    uint32_t  boot_ms;
    bool      first;
    uint32_t  spi_win_start, spi_win_bad0;
    bool      spi_burst;
    uint8_t   pend_can;
    bool      pend_recover;
    uint32_t  now_ms;           /* time of the last step */
} ctl_t;

void ctl_init(ctl_t *c, const ctl_params_t *p);
void ctl_set_params(ctl_t *c, const ctl_params_t *p);
void ctl_step(ctl_t *c, const ctl_in_t *in, ctl_out_t *out);

/* Commands. @p now_ms is the caller's time (same clock as ctl_in_t.now_ms). */
ctl_arm_why_t ctl_cmd_arm(ctl_t *c, ctl_src_t src, bool arm);
ctl_result_t  ctl_cmd_estop(ctl_t *c);
ctl_result_t  ctl_cmd_clear(ctl_t *c, uint32_t mask);
ctl_result_t  ctl_cmd_twist(ctl_t *c, ctl_src_t src, uint32_t now_ms, int16_t vx_mm_s, int16_t wz_mrad_s, uint16_t accel);
ctl_result_t  ctl_cmd_wheels(ctl_t *c, ctl_src_t src, uint32_t now_ms, const int16_t rpm_x10[CTL_WHEELS]);
ctl_result_t  ctl_cmd_duty(ctl_t *c, ctl_src_t src, uint32_t now_ms, const int16_t duty[CTL_WHEELS]);
ctl_result_t  ctl_set_owner(ctl_t *c, ctl_src_t owner);

/** DRIVE_TWIST needs a fitted driver on each side: left (1 or 3) and right (2 or 4). */
bool ctl_can_twist(uint8_t fitted);

/* ---- pure math, also unit tested ---- */
/** Twist -> wheel rpm (left, right), scaled down together if either exceeds max_rpm. */
void  ctl_twist_to_rpm(const ctl_params_t *p, float vx_mm_s, float wz_rad_s, float *rpm_l, float *rpm_r);
/** Wheel rpm (left, right) -> twist (for odometry on the Pi side; documented, tested). */
void  ctl_rpm_to_twist(const ctl_params_t *p, float rpm_l, float rpm_r, float *vx_mm_s, float *wz_rad_s);
/** Move @p x toward @p target by at most @p step. */
float ctl_slew(float x, float target, float step);
/** Tilt from the gravity vector: angle between body Z and vertical, degrees. */
float ctl_tilt_deg(const float acc_g[3]);

const char *ctl_state_name(uint8_t st);
const char *ctl_fault_name(unsigned bit);
const char *ctl_arm_why_name(ctl_arm_why_t w);

#endif /* ELENA_CTL_CORE_H */

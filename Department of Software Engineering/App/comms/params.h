/**
 * @file    params.h
 * @brief   L4: parameter table shared by SPI (SET_PARAM / GET_PARAM / SAVE_PARAMS) and the console
 *          (`param`). Values are f32, each with a range and a default. Stored in the last 8 KB flash
 *          sector (bank 2) with a CRC; a bad or missing block loads the defaults and sets
 *          params_invalid() (fault PARAM_INVALID, cleared by a successful save).
 *
 * The table and range checks are pure code (tests/host); flash access is in params_flash.c.
 * Ids are stable: never renumber, only append. Values marked "L5" are used by the control layer.
 */
#ifndef ELENA_PARAMS_H
#define ELENA_PARAMS_H

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    P_TABLE_VERSION = 0,    /* read only */
    P_TRACK_WIDTH_MM,       /* L5 skid-steer: distance between left and right wheel centres */
    P_WHEEL_DIAM_MM,        /* L5 kinematics */
    P_ENC_CPR,              /* encoder counts per wheel revolution (after the gearbox) */
    P_MAX_WHEEL_RPM,        /* L5 command clamp */
    P_ACCEL_MAX,            /* mm/s^2, used when DRIVE_TWIST accel_max is 0 */
    P_CMD_STALE_MS,         /* CMD_STALE fault */
    P_HOST_TIMEOUT_MS,      /* HOST_TIMEOUT fault */
    P_DRV_OFFLINE_MS,       /* DRVn_OFFLINE fault */
    P_VBUS_LOW_V,           /* "uvlo": VBUS_LOW fault, 0 = off. Must stay below P_VBUS_HIGH_V */
    P_VBUS_HIGH_V,          /* "ovp": VBUS_HIGH fault, 0 = off */
    P_TILT_MAX_DEG,         /* TILT fault */
    P_TILT_TIME_MS,
    P_IMU_ACCEL_FS,         /* 0 16 g, 1 8 g, 2 4 g, 3 2 g (applied at the next boot) */
    P_IMU_GYRO_FS,          /* 0 2000, 1 1000, 2 500, 3 250, 4 125 dps (next boot) */
    P_WHEEL_INVERT,         /* L5: bit n-1 set = wheel n turns the other way (mirrored motor). Was spare15 */
    P_DRV_FITTED,           /* L5: bit n-1 set = driver n is fitted. 15 = robot, anything else = test mode */
    /* Protection limits checked by the Hat, 0 = off. UVLO and OVP are P_VBUS_LOW_V and P_VBUS_HIGH_V. */
    P_OCP_A,                /* OVERCURRENT fault: motor current of any fitted driver */
    P_OCP_TIME_MS,          /* ... for this long */
    P_OTP_DRV_C,            /* DRV_OVERTEMP fault */
    P_OTP_MOT_C,            /* MOTOR_OVERTEMP fault (drivers with a motor sensor) */
    P_COUNT
} param_id_t;

typedef enum { PRM_OK = 0, PRM_UNKNOWN = 1, PRM_RANGE = 2, PRM_READONLY = 3, PRM_ARMED = 4,
               PRM_CONFLICT = 5 /* uvlo would not be below ovp */ } prm_status_t;

typedef struct {
    const char *name;
    float       def, min, max;
    bool        read_only;
    const char *unit;
} param_info_t;

/** Load from flash (or defaults). Call once at boot, before anything reads a parameter. */
void params_init(void);

float          param_get(param_id_t id);
prm_status_t   param_get_checked(uint16_t id, float *value);
/** Set in RAM. Checks the range and that uvlo stays below ovp. Use params_save() to keep it across a reboot. */
prm_status_t   param_set(uint16_t id, float value);
const param_info_t *param_info(uint16_t id);   /**< NULL for an unknown id */
void           params_defaults(void);          /**< RAM only */

/** Write all values to flash. @return true on success (also clears params_invalid). Blocks ~20 ms. */
bool params_save(void);
/** The flash block was missing or failed its CRC at boot, defaults are in use. */
bool params_invalid(void);
/** Number of saves done (this boot) and of the stored block (lifetime counter in flash). */
uint32_t params_save_count(void);
/** Set one value and write only that one: other values changed in RAM but not saved stay unsaved.
 *  @return false if it is out of range, the flash write failed, or there is no valid block to update
 *  (params_invalid(); the RAM value is set anyway, use params_save()). Blocks ~20 ms. */
bool params_save_one(param_id_t id, float value);

/* ---- pure helpers, also used by tests/host ---- */
/** Take over a whole stored table. A value out of today's range gets its default, and so do uvlo and ovp
 *  together if they contradict each other. */
void params_load(const float stored[P_COUNT]);
#define PARAMS_MAGIC     0x50524D31u   /* "PRM1" */
#define PARAMS_COUNT_MIN 16u           /* table size of the first released firmware (0.4.0, 0.5.0) */
#define PARAMS_BLOB_LEN  ((16u + 4u * (uint32_t)P_COUNT + 2u + 15u) & ~15u)   /* header + values + crc, padded to 16 */
/** Serialise / check the flash image. Parse also accepts a block saved by an older firmware with fewer
 *  parameters: its values are kept and the new parameters get their defaults. */
void params_blob_build(uint8_t blob[PARAMS_BLOB_LEN], const float values[P_COUNT], uint32_t save_count);
bool params_blob_parse(const uint8_t blob[PARAMS_BLOB_LEN], float values[P_COUNT], uint32_t *save_count);

#endif /* ELENA_PARAMS_H */

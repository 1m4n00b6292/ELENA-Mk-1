/**
 * @file    params.c
 * @brief   Parameter table, see params.h. Flash storage in params_flash.c.
 */
#include "params.h"
#include <string.h>
#include "crc.h"

#define TABLE_VERSION 1.0f

static const param_info_t info[P_COUNT] = {
    [P_TABLE_VERSION]   = { "table_version",   TABLE_VERSION, 0,     1000,   true,  ""      },
    [P_TRACK_WIDTH_MM]  = { "track_width",     400.0f,        50,    2000,   false, "mm"    },
    [P_WHEEL_DIAM_MM]   = { "wheel_diam",      150.0f,        20,    1000,   false, "mm"    },
    [P_ENC_CPR]         = { "enc_cpr",         8192.0f,       1,     1e6f,   false, "cnt/rev" },
    [P_MAX_WHEEL_RPM]   = { "max_wheel_rpm",   300.0f,        1,     3000,   false, "rpm"   },
    [P_ACCEL_MAX]       = { "accel_max",       1000.0f,       10,    20000,  false, "mm/s2" },
    [P_CMD_STALE_MS]    = { "cmd_stale",       200.0f,        20,    2000,   false, "ms"    },
    [P_HOST_TIMEOUT_MS] = { "host_timeout",    500.0f,        50,    5000,   false, "ms"    },
    [P_DRV_OFFLINE_MS]  = { "drv_offline",     30.0f,         10,    1000,   false, "ms"    },
    [P_VBUS_LOW_V]      = { "uvlo",            20.0f,         0,     40,     false, "V"     },
    [P_VBUS_HIGH_V]     = { "ovp",             30.0f,         0,     40,     false, "V"     },
    [P_TILT_MAX_DEG]    = { "tilt_max",        30.0f,         1,     90,     false, "deg"   },
    [P_TILT_TIME_MS]    = { "tilt_time",       200.0f,        0,     5000,   false, "ms"    },
    [P_IMU_ACCEL_FS]    = { "imu_accel_fs",    2.0f,          0,     3,      false, "enum"  },
    [P_IMU_GYRO_FS]     = { "imu_gyro_fs",     2.0f,          0,     4,      false, "enum"  },
    [P_WHEEL_INVERT]    = { "wheel_invert",    0.0f,          0,     15,     false, "mask"  },
    [P_DRV_FITTED]      = { "drv_fitted",      15.0f,         0,     15,     false, "mask"  },
    [P_OCP_A]           = { "ocp",             0.0f,          0,     300,    false, "A"     },
    [P_OCP_TIME_MS]     = { "ocp_time",        100.0f,        0,     5000,   false, "ms"    },
    [P_OTP_DRV_C]       = { "otp_drv",         0.0f,          0,     120,    false, "degC"  },
    [P_OTP_MOT_C]       = { "otp_mot",         0.0f,          0,     120,    false, "degC"  },
};

static float values[P_COUNT];

const param_info_t *param_info(uint16_t id) { return id < P_COUNT ? &info[id] : 0; }

void params_defaults(void)
{
    for (unsigned i = 0; i < P_COUNT; i++) { values[i] = info[i].def; }
}

float param_get(param_id_t id) { return values[id]; }

prm_status_t param_get_checked(uint16_t id, float *value)
{
    if (id >= P_COUNT) { return PRM_UNKNOWN; }
    *value = values[id];
    return PRM_OK;
}

static bool in_range(uint16_t id, float v) { return v >= info[id].min && v <= info[id].max; }   /* false for NaN */

/* 0 switches a limit off, so ovp 0 goes with any uvlo */
static bool limits_ok(float uvlo, float ovp) { return ovp == 0.0f || uvlo < ovp; }

void params_load(const float stored[P_COUNT])
{
    for (uint16_t i = 0; i < P_COUNT; i++) {
        values[i] = (!info[i].read_only && in_range(i, stored[i])) ? stored[i] : info[i].def;
    }
    if (!limits_ok(values[P_VBUS_LOW_V], values[P_VBUS_HIGH_V])) {
        values[P_VBUS_LOW_V]  = info[P_VBUS_LOW_V].def;
        values[P_VBUS_HIGH_V] = info[P_VBUS_HIGH_V].def;
    }
}

prm_status_t param_set(uint16_t id, float value)
{
    if (id >= P_COUNT)                                  { return PRM_UNKNOWN; }
    if (info[id].read_only)                             { return PRM_READONLY; }
    if (!in_range(id, value))                           { return PRM_RANGE; }
    if ((id == P_VBUS_LOW_V && !limits_ok(value, values[P_VBUS_HIGH_V])) ||
        (id == P_VBUS_HIGH_V && !limits_ok(values[P_VBUS_LOW_V], value))) { return PRM_CONFLICT; }
    values[id] = value;
    return PRM_OK;
}

/* Blob: magic u32, count u16, reserved u16, save_count u32, reserved u32, values f32 x N,
 * crc16 over everything before it, then zero padding to a multiple of 16 (flash quad-words). */
static inline void put32(uint8_t *p, uint32_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); p[2] = (uint8_t)(v >> 16); p[3] = (uint8_t)(v >> 24); }
static inline uint32_t get32(const uint8_t *p)   { return p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24); }

void params_blob_build(uint8_t b[PARAMS_BLOB_LEN], const float v[P_COUNT], uint32_t save_count)
{
    memset(b, 0, PARAMS_BLOB_LEN);
    put32(&b[0], PARAMS_MAGIC);
    b[4] = (uint8_t)P_COUNT;
    put32(&b[8], save_count);
    for (unsigned i = 0; i < P_COUNT; i++) {
        uint32_t u; memcpy(&u, &v[i], 4); put32(&b[16 + 4 * i], u);
    }
    const uint32_t n = 16u + 4u * P_COUNT;
    const uint16_t crc = crc16_ccitt_sw(b, n);
    b[n] = (uint8_t)crc; b[n + 1] = (uint8_t)(crc >> 8);
}

bool params_blob_parse(const uint8_t b[PARAMS_BLOB_LEN], float v[P_COUNT], uint32_t *save_count)
{
    const uint32_t count = b[4];                    /* fewer than P_COUNT: saved by an older firmware */
    const uint32_t n = 16u + 4u * count;
    if (get32(&b[0]) != PARAMS_MAGIC || count < PARAMS_COUNT_MIN || count > P_COUNT) { return false; }
    if (crc16_ccitt_sw(b, n) != (uint16_t)(b[n] | (b[n + 1] << 8))) { return false; }
    for (unsigned i = 0; i < P_COUNT; i++) {
        if (i >= count) { v[i] = info[i].def; continue; }
        const uint32_t u = get32(&b[16 + 4 * i]); memcpy(&v[i], &u, 4);
    }
    *save_count = get32(&b[8]);
    return true;
}

/* Used by params_flash.c */
float *params_values_rw(void) { return values; }

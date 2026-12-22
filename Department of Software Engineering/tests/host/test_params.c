/**
 * @file    test_params.c
 * @brief   PC unit test of the parameter table (ranges, read-only) and the flash block format.
 */
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "params.h"
#include "crc.h"

static int failures;
#define CHECK(what, cond)                                                   \
    do {                                                                    \
        const int ok_ = (cond);                                             \
        printf("%-60s %s\n", what, ok_ ? "ok" : "FAIL");                    \
        if (!ok_) { failures++; }                                           \
    } while (0)

float *params_values_rw(void);

int main(void)
{
    params_defaults();
    CHECK("defaults: track_width 400", param_get(P_TRACK_WIDTH_MM) == 400.0f);
    CHECK("PARAMS_BLOB_LEN multiple of 16", PARAMS_BLOB_LEN % 16u == 0u);
    CHECK("set track_width 450 -> OK", param_set(P_TRACK_WIDTH_MM, 450.0f) == PRM_OK && param_get(P_TRACK_WIDTH_MM) == 450.0f);
    CHECK("set track_width 10 -> RANGE, value kept", param_set(P_TRACK_WIDTH_MM, 10.0f) == PRM_RANGE && param_get(P_TRACK_WIDTH_MM) == 450.0f);
    CHECK("set NaN -> RANGE", param_set(P_TRACK_WIDTH_MM, NAN) == PRM_RANGE);
    CHECK("set table_version -> READONLY", param_set(P_TABLE_VERSION, 2.0f) == PRM_READONLY);
    CHECK("set id 99 -> UNKNOWN", param_set(99, 1.0f) == PRM_UNKNOWN);
    float v;
    CHECK("get id 99 -> UNKNOWN", param_get_checked(99, &v) == PRM_UNKNOWN);
    CHECK("param_info(99) == NULL", param_info(99) == NULL);

    uint8_t blob[PARAMS_BLOB_LEN];
    float back[P_COUNT];
    uint32_t cnt = 0;
    params_blob_build(blob, params_values_rw(), 7);
    CHECK("blob round trip", params_blob_parse(blob, back, &cnt) && cnt == 7 &&
                             memcmp(back, params_values_rw(), sizeof(back)) == 0);
    blob[20] ^= 0x01;
    CHECK("blob with one flipped bit -> rejected", !params_blob_parse(blob, back, &cnt));
    memset(blob, 0xFF, sizeof(blob));
    CHECK("erased flash (all FF) -> rejected", !params_blob_parse(blob, back, &cnt));

    /* block saved by firmware 0.4.0 / 0.5.0: 16 parameters, 96 bytes, CRC right after the values */
    uint8_t old[96];
    const uint32_t old_n = 16u + 4u * PARAMS_COUNT_MIN;
    params_defaults();
    param_set(P_TRACK_WIDTH_MM, 450.0f);
    param_set(P_WHEEL_INVERT, 10.0f);
    params_blob_build(blob, params_values_rw(), 7);
    memset(old, 0, sizeof(old));
    memcpy(old, blob, old_n);
    old[4] = (uint8_t)PARAMS_COUNT_MIN;
    const uint16_t crc = crc16_ccitt_sw(old, old_n);
    old[old_n] = (uint8_t)crc; old[old_n + 1u] = (uint8_t)(crc >> 8);
    memset(blob, 0xFF, sizeof(blob));
    memcpy(blob, old, sizeof(old) < sizeof(blob) ? sizeof(old) : sizeof(blob));
    memset(back, 0, sizeof(back));
    CHECK("16-parameter block from 0.5.0 -> accepted", params_blob_parse(blob, back, &cnt) && cnt == 7);
    CHECK("... its values are kept", back[P_TRACK_WIDTH_MM] == 450.0f && back[P_WHEEL_INVERT] == 10.0f);
    CHECK("... drv_fitted gets its default, all four", back[P_DRV_FITTED] == 15.0f);
    CHECK("... new protection limits start off", back[P_OCP_A] == 0.0f && back[P_OTP_DRV_C] == 0.0f && back[P_OTP_MOT_C] == 0.0f);
    blob[20] ^= 0x01;
    CHECK("... with one flipped bit -> rejected", !params_blob_parse(blob, back, &cnt));
    params_blob_build(blob, params_values_rw(), 7);
    blob[4] = (uint8_t)(P_COUNT + 1);
    CHECK("block from a newer table -> rejected", !params_blob_parse(blob, back, &cnt));
    CHECK("set drv_fitted 3 -> OK, 16 -> RANGE", param_set(P_DRV_FITTED, 3.0f) == PRM_OK && param_set(P_DRV_FITTED, 16.0f) == PRM_RANGE);

    /* uvlo must stay below ovp (defaults 20 / 30) */
    params_defaults();
    CHECK("set uvlo 30 with ovp 30 -> CONFLICT, value kept", param_set(P_VBUS_LOW_V, 30.0f) == PRM_CONFLICT && param_get(P_VBUS_LOW_V) == 20.0f);
    CHECK("set ovp 20 with uvlo 20 -> CONFLICT, value kept", param_set(P_VBUS_HIGH_V, 20.0f) == PRM_CONFLICT && param_get(P_VBUS_HIGH_V) == 30.0f);
    CHECK("ovp 0 (off) -> OK, then any uvlo", param_set(P_VBUS_HIGH_V, 0.0f) == PRM_OK && param_set(P_VBUS_LOW_V, 35.0f) == PRM_OK);
    CHECK("ovp back on below uvlo -> CONFLICT", param_set(P_VBUS_HIGH_V, 30.0f) == PRM_CONFLICT);
    param_set(P_VBUS_HIGH_V, 40.0f);
    memcpy(back, params_values_rw(), sizeof(back));
    params_defaults();
    params_load(back);
    CHECK("load uvlo 35 / ovp 40, both above the default ovp -> kept", param_get(P_VBUS_LOW_V) == 35.0f && param_get(P_VBUS_HIGH_V) == 40.0f);
    back[P_VBUS_HIGH_V] = 25.0f; back[P_TRACK_WIDTH_MM] = 5.0f; back[P_WHEEL_DIAM_MM] = 160.0f; back[P_TABLE_VERSION] = 9.0f;
    params_load(back);
    CHECK("load uvlo 35 / ovp 25 -> both defaults", param_get(P_VBUS_LOW_V) == 20.0f && param_get(P_VBUS_HIGH_V) == 30.0f);
    CHECK("... out of range -> default, good value kept, version fixed", param_get(P_TRACK_WIDTH_MM) == 400.0f &&
          param_get(P_WHEEL_DIAM_MM) == 160.0f && param_get(P_TABLE_VERSION) == 1.0f);

    printf(failures ? "%d FAILED\n" : "ALL PASS\n", failures);
    return failures ? 1 : 0;
}

/**
 * @file    test_params.c
 * @brief   PC unit test of the parameter table (ranges, read-only) and the flash block format.
 */
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "params.h"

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

    printf(failures ? "%d FAILED\n" : "ALL PASS\n", failures);
    return failures ? 1 : 0;
}

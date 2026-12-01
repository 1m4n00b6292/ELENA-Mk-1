/**
 * @file    test_unidrive.c
 * @brief   PC unit test of the UNIDRIVE frame packing / parsing against the frame spec examples,
 *          plus encoder unwrap across the i16 wrap in both directions.
 *          Build and run: see tests/host/CMakeLists.txt
 */
#include <stdio.h>
#include <string.h>
#include "unidrive_proto.h"
#include "crc.h"

static int failures;

#define CHECK(what, cond)                                                   \
    do {                                                                    \
        const int ok_ = (cond);                                             \
        printf("%-58s %s\n", what, ok_ ? "ok" : "FAIL");                    \
        if (!ok_) { failures++; }                                           \
    } while (0)

static void dump(const uint8_t *d, unsigned n)
{
    printf("    ");
    for (unsigned i = 0; i < n; i++) { printf(" %02X", d[i]); }
    printf("\n");
}

int main(void)
{
    uint8_t d[8];

    /* Spec: ID 0x202 40 06 02 37 00 00 00 12 */
    static const uint8_t want202[8] = { 0x40, 0x06, 0x02, 0x37, 0x00, 0x00, 0x00, 0x12 };
    const ud_speed_cmd_t c = { .setpoint = 1600, .mode = UD_MODE_SPEED, .counter = 0x37, .accel_max = 0, .flags = 0 };
    CHECK("pack SPEED_CMD returns DLC 8", ud_pack_speed_cmd(&c, d) == 8);
    CHECK("pack SPEED_CMD == spec 0x202 example", memcmp(d, want202, 8) == 0);
    dump(d, 8);

    const ud_speed_cmd_t neg = { .setpoint = -1234, .mode = UD_MODE_DUTY, .counter = 0xFF, .accel_max = 500, .flags = 1 };
    ud_pack_speed_cmd(&neg, d);
    CHECK("pack SPEED_CMD negative setpoint, accel, flags",
          d[0] == 0x2E && d[1] == 0xFB && d[2] == 3 && d[3] == 0xFF && d[4] == 0xF4 && d[5] == 0x01 && d[6] == 1 &&
          d[7] == crc8_j1850(d, 7));

    /* Spec: ID 0x282 36 06 B6 00 FE D0 37 E4 -> 1590, 182, -12034, 0x37 */
    static const uint8_t fb282[8] = { 0x36, 0x06, 0xB6, 0x00, 0xFE, 0xD0, 0x37, 0xE4 };
    ud_feedback_t fb;
    CHECK("parse FEEDBACK spec example OK", ud_parse_feedback(fb282, 8, &fb) == UD_OK);
    CHECK("  speed 1590 (159.0 rpm)", fb.speed == 1590);
    CHECK("  current 182 (1.82 A)", fb.current == 182);
    CHECK("  enc -12034", fb.enc == -12034);
    CHECK("  counter 0x37", fb.counter == 0x37);

    uint8_t bad[8];
    memcpy(bad, fb282, 8);
    bad[2] ^= 0x01;
    CHECK("parse FEEDBACK one flipped bit -> CRC error", ud_parse_feedback(bad, 8, &fb) == UD_ERR_CRC);
    CHECK("parse FEEDBACK DLC 7 -> DLC error", ud_parse_feedback(fb282, 7, &fb) == UD_ERR_DLC);

    /* STATUS: enabled, faults 0x10, 24.00 V, 41 C, no motor sensor, counter 9 */
    uint8_t s[8] = { 2, 0x10, 0x60, 0x09, 41, 0x80, 9, 0 };
    s[7] = crc8_j1850(s, 7);
    ud_status_t st;
    CHECK("parse STATUS OK", ud_parse_status(s, 8, &st) == UD_OK);
    CHECK("  state 2, faults 0x10, vbus 2400, Tdrv 41, Tmot -128, counter 9",
          st.state == 2 && st.faults == 0x10 && st.vbus == 2400 && st.t_drv == 41 && st.t_mot == UD_T_MOT_NONE &&
          st.counter == 9);

    /* CONTROL e-stop to all */
    CHECK("pack CONTROL e-stop all -> DLC 2, 80 00", ud_pack_control(UD_CTL_ESTOP, 0, d) == 2 && d[0] == 0x80 && d[1] == 0);

    /* PARAM round trip: write index 12 = 0.8f */
    ud_param_t p = { .op = UD_P_WRITE, .index = 12, .value.f = 0.8f }, q;
    ud_pack_param(&p, d);
    CHECK("pack PARAM write 12 = 0.8: 02 0C 00 00 CD CC 4C 3F",
          d[0] == 2 && d[1] == 12 && d[2] == 0 && d[3] == 0 && d[4] == 0xCD && d[5] == 0xCC && d[6] == 0x4C && d[7] == 0x3F);
    CHECK("parse PARAM round trip", ud_parse_param(d, 8, &q) == UD_OK && q.op == 2 && q.index == 12 && q.value.f == 0.8f);

    uint32_t ver;
    const uint8_t boot[4] = { 1, 2, 3, 4 };
    CHECK("parse BOOT DLC 4", ud_parse_boot(boot, 4, &ver) == UD_OK && ver == 0x04030201u);
    CHECK("parse BOOT DLC 8 -> DLC error", ud_parse_boot(boot, 8, &ver) == UD_ERR_DLC);

    /* ID decode */
    ud_id_t id;
    CHECK("decode 0x282 -> FEEDBACK node 2", ud_decode_id(0x282, &id) && id.func == UD_ID_FEEDBACK && id.node == 2);
    CHECK("decode 0x084 -> FAULT_EVENT node 4", ud_decode_id(0x084, &id) && id.func == UD_ID_FAULT_EVENT && id.node == 4);
    CHECK("decode 0x704 -> BOOT node 4", ud_decode_id(0x704, &id) && id.func == UD_ID_BOOT && id.node == 4);
    CHECK("decode 0x285 rejected (node 5)", !ud_decode_id(0x285, &id));
    CHECK("decode 0x280 rejected (node 0)", !ud_decode_id(0x280, &id));
    CHECK("decode 0x202 rejected (H562 to driver)", !ud_decode_id(0x202, &id));

    /* Encoder unwrap */
    ud_enc_t e;
    ud_enc_init(&e);
    CHECK("enc first sample sets pos 0", ud_enc_update(&e, 30000) == 0);
    CHECK("enc +4000 across +32767 wrap (30000 -> -31536)", ud_enc_update(&e, (int16_t)-31536) == 4000);
    CHECK("enc -4000 back across the wrap (-31536 -> 30000)", ud_enc_update(&e, 30000) == 0);
    int32_t pos = 0;
    int16_t raw = 0;
    ud_enc_init(&e);
    ud_enc_update(&e, 0);
    for (int i = 0; i < 1000; i++) { raw = (int16_t)(uint16_t)((uint16_t)raw + 3000u); pos = ud_enc_update(&e, raw); }
    CHECK("enc 1000 x +3000 = +3000000 (wraps ~46 times)", pos == 3000000);
    for (int i = 0; i < 2000; i++) { raw = (int16_t)(uint16_t)((uint16_t)raw - 2500u); pos = ud_enc_update(&e, raw); }
    CHECK("enc then 2000 x -2500 = -2000000", pos == -2000000);
    ud_enc_rebase(&e);
    CHECK("enc rebase keeps pos, next raw is new baseline", ud_enc_update(&e, 0) == -2000000);
    CHECK("enc after rebase counts from new baseline", ud_enc_update(&e, 100) == -1999900);

    printf("\n%s (%d failure%s)\n", failures ? "FAILED" : "ALL PASS", failures, failures == 1 ? "" : "s");
    return failures ? 1 : 0;
}

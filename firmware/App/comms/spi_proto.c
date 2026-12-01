/**
 * @file    spi_proto.c
 * @brief   SPI frame packing and parsing, see spi_proto.h.
 */
#include "spi_proto.h"
#include <string.h>
#include "crc.h"

static inline void put16(uint8_t *p, uint16_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }
static inline void put32(uint8_t *p, uint32_t v) { put16(p, (uint16_t)v); put16(p + 2, (uint16_t)(v >> 16)); }
static inline uint16_t get16(const uint8_t *p)   { return (uint16_t)(p[0] | ((uint16_t)p[1] << 8)); }
static inline uint32_t get32(const uint8_t *p)   { return get16(p) | ((uint32_t)get16(p + 2) << 16); }
static inline float getf(const uint8_t *p)       { uint32_t u = get32(p); float f; memcpy(&f, &u, 4); return f; }
static inline void putf(uint8_t *p, float f)     { uint32_t u; memcpy(&u, &f, 4); put32(p, u); }

static void seal(uint8_t *f)
{
    put16(&f[62], crc16_ccitt_sw(f, 62));
}

void sp_build_frame(uint8_t frame[SP_FRAME_LEN], uint8_t type, uint8_t seq, uint8_t flags,
                    const uint8_t *payload, uint8_t len)
{
    memset(frame, 0, SP_FRAME_LEN);
    if (len > SP_PAYLOAD_MAX) { len = SP_PAYLOAD_MAX; }
    frame[0] = SP_SOF;
    frame[1] = SP_VER;
    frame[2] = type;
    frame[3] = seq;
    frame[4] = len;
    frame[5] = flags;
    if (payload && len) { memcpy(&frame[6], payload, len); }
    seal(frame);
}

/* Exact payload length of each command TYPE, 0xFF = unknown type. */
static uint8_t expected_len(uint8_t type)
{
    switch (type) {
    case SP_T_POLL:         return 0;
    case SP_T_DRIVE_TWIST:  return 8;
    case SP_T_WHEEL_SPEED:  return 8;
    case SP_T_WHEEL_DUTY:   return 8;
    case SP_T_ARM:          return 3;
    case SP_T_ESTOP:        return 0;
    case SP_T_CLEAR_FAULTS: return 4;
    case SP_T_SET_PARAM:    return 6;
    case SP_T_GET_PARAM:    return 2;
    case SP_T_SAVE_PARAMS:  return 2;
    case SP_T_REBOOT:       return 3;
    default:                return 0xFFu;
    }
}

sp_ack_t sp_parse_cmd(const uint8_t f[SP_FRAME_LEN], sp_cmd_t *c)
{
    memset(c, 0, sizeof(*c));
    c->type  = f[2];
    c->seq   = f[3];
    c->len   = f[4];
    c->flags = f[5];
    if (f[0] != SP_SOF || f[1] != SP_VER)            { return SP_ACK_BAD_CRC; }
    if (crc16_ccitt_sw(f, 62) != get16(&f[62]))      { return SP_ACK_BAD_CRC; }
    const uint8_t want = expected_len(c->type);
    if (want == 0xFFu)                               { return SP_ACK_UNKNOWN_TYPE; }
    if (c->len != want)                              { return SP_ACK_BAD_LEN; }

    const uint8_t *p = &f[6];
    switch (c->type) {
    case SP_T_DRIVE_TWIST:
        c->u.twist.vx = (int16_t)get16(&p[0]);
        c->u.twist.vy = (int16_t)get16(&p[2]);
        c->u.twist.wz = (int16_t)get16(&p[4]);
        c->u.twist.accel_max = get16(&p[6]);
        break;
    case SP_T_WHEEL_SPEED:
    case SP_T_WHEEL_DUTY:
        for (int i = 0; i < 4; i++) { c->u.wheels.w[i] = (int16_t)get16(&p[2 * i]); }
        break;
    case SP_T_ARM:
        c->u.arm.key = get16(&p[0]);
        c->u.arm.arm = p[2];
        if (c->u.arm.key != SP_KEY_ARM)              { return SP_ACK_BAD_KEY; }
        break;
    case SP_T_CLEAR_FAULTS:
        c->u.clear.mask = get32(&p[0]);
        break;
    case SP_T_SET_PARAM:
        c->u.set_param.id = get16(&p[0]);
        c->u.set_param.value = getf(&p[2]);
        break;
    case SP_T_GET_PARAM:
        c->u.get_param.id = get16(&p[0]);
        break;
    case SP_T_SAVE_PARAMS:
        c->u.save.key = get16(&p[0]);
        if (c->u.save.key != SP_KEY_SAVE)            { return SP_ACK_BAD_KEY; }
        break;
    case SP_T_REBOOT:
        c->u.reboot.key = get16(&p[0]);
        c->u.reboot.target = p[2];
        if (c->u.reboot.key != SP_KEY_REBOOT)        { return SP_ACK_BAD_KEY; }
        break;
    default:
        break;
    }
    return SP_ACK_OK;
}

void sp_build_telemetry(uint8_t f[SP_FRAME_LEN], uint8_t seq, uint8_t flags, const sp_telemetry_t *t)
{
    uint8_t p[SP_PAYLOAD_MAX];
    p[0] = t->ack_seq;
    p[1] = t->ack_result;
    p[2] = t->state;
    p[3] = t->drv_online;
    put32(&p[4], t->faults);
    put32(&p[8], t->time_us);
    for (int i = 0; i < 3; i++) { put16(&p[12 + 2 * i], (uint16_t)t->acc[i]); }
    for (int i = 0; i < 3; i++) { put16(&p[18 + 2 * i], (uint16_t)t->gyr[i]); }
    put16(&p[24], (uint16_t)t->imu_temp);
    for (int i = 0; i < 4; i++) { put16(&p[26 + 2 * i], (uint16_t)t->wheel_spd[i]); }
    for (int i = 0; i < 4; i++) { put32(&p[34 + 4 * i], (uint32_t)t->wheel_pos[i]); }
    for (int i = 0; i < 4; i++) { p[50 + i] = t->motor_i[i]; }
    put16(&p[54], t->vbus);
    sp_build_frame(f, SP_T_TELEMETRY, seq, flags, p, SP_PAYLOAD_MAX);
}

void sp_build_param_reply(uint8_t f[SP_FRAME_LEN], uint8_t seq, uint8_t flags, const sp_param_reply_t *r)
{
    uint8_t p[7];
    put16(&p[0], r->id);
    p[2] = r->status;
    putf(&p[3], r->value);
    sp_build_frame(f, SP_T_PARAM_REPLY, seq, flags, p, sizeof(p));
}

const char *sp_type_name(uint8_t type)
{
    switch (type) {
    case SP_T_POLL:         return "POLL";
    case SP_T_DRIVE_TWIST:  return "DRIVE_TWIST";
    case SP_T_WHEEL_SPEED:  return "WHEEL_SPEED";
    case SP_T_WHEEL_DUTY:   return "WHEEL_DUTY";
    case SP_T_ARM:          return "ARM";
    case SP_T_ESTOP:        return "ESTOP";
    case SP_T_CLEAR_FAULTS: return "CLEAR_FAULTS";
    case SP_T_SET_PARAM:    return "SET_PARAM";
    case SP_T_GET_PARAM:    return "GET_PARAM";
    case SP_T_SAVE_PARAMS:  return "SAVE_PARAMS";
    case SP_T_REBOOT:       return "REBOOT";
    case SP_T_TELEMETRY:    return "TELEMETRY";
    case SP_T_PARAM_REPLY:  return "PARAM_REPLY";
    default:                return "?";
    }
}

const char *sp_ack_name(uint8_t ack)
{
    static const char *const n[] = { "OK", "bad CRC/header", "unknown TYPE", "bad LEN", "refused", "bad key", "short transfer" };
    return ack < 7u ? n[ack] : "?";
}

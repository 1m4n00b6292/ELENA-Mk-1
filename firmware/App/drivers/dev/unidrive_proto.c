/**
 * @file    unidrive_proto.c
 * @brief   UNIDRIVE V1 frame packing and parsing, see unidrive_proto.h.
 */
#include "unidrive_proto.h"
#include <string.h>
#include "crc.h"

static inline void put16(uint8_t *p, uint16_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }
static inline uint16_t get16(const uint8_t *p)   { return (uint16_t)(p[0] | ((uint16_t)p[1] << 8)); }
static inline void put32(uint8_t *p, uint32_t v) { put16(p, (uint16_t)v); put16(p + 2, (uint16_t)(v >> 16)); }
static inline uint32_t get32(const uint8_t *p)   { return get16(p) | ((uint32_t)get16(p + 2) << 16); }

static bool crc_ok(const uint8_t *d) { return crc8_j1850(d, 7) == d[7]; }

bool ud_decode_id(uint16_t id, ud_id_t *out)
{
    const uint16_t func = (uint16_t)(id & 0x780u);
    const uint8_t  node = (uint8_t)(id & 0x07Fu);
    if (node < 1u || node > UD_NODES) { return false; }
    switch (func) {
    case UD_ID_FAULT_EVENT: case UD_ID_FEEDBACK: case UD_ID_STATUS:
    case UD_ID_PARAM_RESP:  case UD_ID_BOOT:
        out->func = func;
        out->node = node;
        return true;
    default:
        return false;
    }
}

uint8_t ud_pack_control(uint8_t cmd, uint8_t node, uint8_t d[8])
{
    memset(d, 0, 8);
    d[0] = cmd;
    d[1] = node;
    return 2;
}

uint8_t ud_pack_speed_cmd(const ud_speed_cmd_t *c, uint8_t d[8])
{
    put16(&d[0], (uint16_t)c->setpoint);
    d[2] = (uint8_t)c->mode;
    d[3] = c->counter;
    put16(&d[4], c->accel_max);
    d[6] = c->flags;
    d[7] = crc8_j1850(d, 7);
    return 8;
}

uint8_t ud_pack_param(const ud_param_t *p, uint8_t d[8])
{
    d[0] = p->op;
    put16(&d[1], p->index);
    d[3] = 0;
    put32(&d[4], p->value.u);
    return 8;
}

ud_result_t ud_parse_feedback(const uint8_t *d, uint8_t dlc, ud_feedback_t *out)
{
    if (dlc != 8u)   { return UD_ERR_DLC; }
    if (!crc_ok(d))  { return UD_ERR_CRC; }
    out->speed   = (int16_t)get16(&d[0]);
    out->current = (int16_t)get16(&d[2]);
    out->enc     = (int16_t)get16(&d[4]);
    out->counter = d[6];
    return UD_OK;
}

ud_result_t ud_parse_status(const uint8_t *d, uint8_t dlc, ud_status_t *out)
{
    if (dlc != 8u)   { return UD_ERR_DLC; }
    if (!crc_ok(d))  { return UD_ERR_CRC; }
    out->state   = d[0];
    out->faults  = d[1];
    out->vbus    = get16(&d[2]);
    out->t_drv   = (int8_t)d[4];
    out->t_mot   = (int8_t)d[5];
    out->counter = d[6];
    return UD_OK;
}

ud_result_t ud_parse_param(const uint8_t *d, uint8_t dlc, ud_param_t *out)
{
    if (dlc != 8u) { return UD_ERR_DLC; }
    out->op      = d[0];
    out->index   = get16(&d[1]);
    out->value.u = get32(&d[4]);
    return UD_OK;
}

ud_result_t ud_parse_boot(const uint8_t *d, uint8_t dlc, uint32_t *version)
{
    if (dlc != 4u) { return UD_ERR_DLC; }
    *version = get32(d);
    return UD_OK;
}

void ud_enc_init(ud_enc_t *e)
{
    e->pos = 0;
    e->last = 0;
    e->valid = false;
}

int32_t ud_enc_update(ud_enc_t *e, int16_t raw)
{
    if (e->valid) {
        /* Difference taken modulo 2^16 and read as signed: correct across the wrap in both directions. */
        const int16_t delta = (int16_t)(uint16_t)((uint16_t)raw - (uint16_t)e->last);
        e->pos = (int32_t)((uint32_t)e->pos + (uint32_t)(int32_t)delta);   /* i32 wraps too, after 2^31 counts */
    }
    e->last = raw;
    e->valid = true;
    return e->pos;
}

void ud_enc_rebase(ud_enc_t *e)
{
    e->valid = false;
}

const char *ud_state_name(uint8_t state)
{
    static const char *const names[] = { "init", "disabled", "enabled", "FAULT", "ESTOP" };
    return state < 5u ? names[state] : "?";
}

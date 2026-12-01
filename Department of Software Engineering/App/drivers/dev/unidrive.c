/**
 * @file    unidrive.c
 * @brief   UNIDRIVE node tracking, see unidrive.h.
 */
#include "unidrive.h"
#include <string.h>
#include "FreeRTOS.h"
#include "task.h"
#include "bsp_time.h"

typedef struct {
    ud_node_t pub;          /* what unidrive_get() copies out */
    ud_enc_t  enc;
    uint32_t  t_fb, t_status, t_any;    /* time_ms() of the last good frame of each kind */
    bool      seen_any;
} node_state_t;

static node_state_t nodes[UD_NODES];

static inline node_state_t *N(uint8_t node) { return &nodes[node - 1u]; }

void unidrive_init(void)
{
    taskENTER_CRITICAL();
    memset(nodes, 0, sizeof(nodes));
    for (unsigned i = 0; i < UD_NODES; i++) {
        ud_enc_init(&nodes[i].enc);
    }
    taskEXIT_CRITICAL();
}

bool unidrive_on_frame(const can_frame_t *f)
{
    ud_id_t id;
    if (!ud_decode_id(f->id, &id)) { return false; }

    node_state_t *n = N(id.node);
    const uint32_t now = time_ms();
    ud_feedback_t fb; ud_status_t st; ud_param_t pr; uint32_t ver;
    ud_result_t r;

    switch (id.func) {
    case UD_ID_FEEDBACK:
        r = ud_parse_feedback(f->data, f->dlc, &fb);
        taskENTER_CRITICAL();
        if (r == UD_OK) {
            n->pub.fb = fb;
            n->pub.enc_pos = ud_enc_update(&n->enc, fb.enc);
            n->pub.have_fb = true;
            n->pub.rx_feedback++;
            if (fb.counter != n->pub.tx_counter) { n->pub.echo_lag++; }
            n->t_fb = now;
        }
        break;
    case UD_ID_STATUS:
    case UD_ID_FAULT_EVENT:
        r = ud_parse_status(f->data, f->dlc, &st);
        taskENTER_CRITICAL();
        if (r == UD_OK) {
            if (id.func == UD_ID_STATUS) {
                if (n->pub.have_status && st.counter == n->pub.status.counter) { n->pub.status_stale++; }
                n->pub.rx_status++;
            } else {
                n->pub.rx_fault_events++;
            }
            n->pub.status = st;
            n->pub.have_status = true;
            n->t_status = now;
        }
        break;
    case UD_ID_PARAM_RESP:
        r = ud_parse_param(f->data, f->dlc, &pr);
        taskENTER_CRITICAL();
        if (r == UD_OK) {
            n->pub.last_param_op = pr.op;
            n->pub.last_param_index = pr.index;
            n->pub.last_param_value = pr.value.u;
            n->pub.param_pending = true;
            n->pub.rx_param++;
        }
        break;
    case UD_ID_BOOT:
        r = ud_parse_boot(f->data, f->dlc, &ver);
        taskENTER_CRITICAL();
        if (r == UD_OK) {
            n->pub.boot_version = ver;
            n->pub.have_boot = true;
            n->pub.rx_boot++;
            ud_enc_rebase(&n->enc);     /* the driver restarted: its count starts again from 0 */
        }
        break;
    default:
        return false;
    }
    /* still inside the critical section here */
    if (r == UD_ERR_CRC)      { n->pub.crc_errors++; }
    else if (r == UD_ERR_DLC) { n->pub.dlc_errors++; }
    else                      { n->t_any = now; n->seen_any = true; }
    taskEXIT_CRITICAL();
    return true;
}

bool unidrive_get(uint8_t node, ud_node_t *out)
{
    if (node < 1u || node > UD_NODES) { return false; }
    const node_state_t *n = N(node);
    const uint32_t now = time_ms();
    taskENTER_CRITICAL();
    *out = n->pub;
    out->fb_age_ms     = n->pub.have_fb     ? now - n->t_fb     : UINT32_MAX;
    out->status_age_ms = n->pub.have_status ? now - n->t_status : UINT32_MAX;
    out->online        = n->seen_any && (now - n->t_any) < UD_ONLINE_MS;
    taskEXIT_CRITICAL();
    return true;
}

void unidrive_clear_stats(uint8_t node)
{
    for (uint8_t i = 1; i <= UD_NODES; i++) {
        if (node != 0u && node != i) { continue; }
        ud_node_t *p = &N(i)->pub;
        taskENTER_CRITICAL();
        p->tx_speed_cmds = p->tx_refused = 0;
        p->rx_feedback = p->rx_status = p->rx_fault_events = p->rx_boot = p->rx_param = 0;
        p->crc_errors = p->dlc_errors = p->status_stale = p->echo_lag = 0;
        taskEXIT_CRITICAL();
    }
}

bool unidrive_send_speed(uint8_t node, ud_mode_t mode, int16_t setpoint, uint16_t accel_max, uint8_t flags)
{
    if (node < 1u || node > UD_NODES) { return false; }
    node_state_t *n = N(node);
    uint8_t d[8];

    taskENTER_CRITICAL();
    const ud_speed_cmd_t c = { .setpoint = setpoint, .mode = mode, .counter = (uint8_t)(n->pub.tx_counter + 1u),
                               .accel_max = accel_max, .flags = flags };
    n->pub.tx_counter = c.counter;
    if (flags & UD_FLAG_RESET_ENC) { ud_enc_rebase(&n->enc); }
    taskEXIT_CRITICAL();

    const uint8_t dlc = ud_pack_speed_cmd(&c, d);
    const bool ok = can_bus_send((uint16_t)(UD_ID_SPEED_CMD + node), d, dlc);
    taskENTER_CRITICAL();
    if (ok) { n->pub.tx_speed_cmds++; } else { n->pub.tx_refused++; }
    taskEXIT_CRITICAL();
    return ok;
}

bool unidrive_send_control(uint8_t cmd, uint8_t node)
{
    if (node > UD_NODES) { return false; }
    uint8_t d[8];
    const uint8_t dlc = ud_pack_control(cmd, node, d);
    return can_bus_send(UD_ID_CONTROL, d, dlc);
}

bool unidrive_send_param(uint8_t node, uint8_t op, uint16_t index, uint32_t value_bits)
{
    if (node < 1u || node > UD_NODES) { return false; }
    uint8_t d[8];
    const ud_param_t p = { .op = op, .index = index, .value.u = value_bits };
    taskENTER_CRITICAL();
    N(node)->pub.param_pending = false;
    taskEXIT_CRITICAL();
    const uint8_t dlc = ud_pack_param(&p, d);
    return can_bus_send((uint16_t)(UD_ID_PARAM_REQ + node), d, dlc);
}

bool unidrive_take_param(uint8_t node, ud_param_t *out)
{
    if (node < 1u || node > UD_NODES) { return false; }
    ud_node_t *p = &N(node)->pub;
    bool got = false;
    taskENTER_CRITICAL();
    if (p->param_pending) {
        out->op = p->last_param_op;
        out->index = p->last_param_index;
        out->value.u = p->last_param_value;
        p->param_pending = false;
        got = true;
    }
    taskEXIT_CRITICAL();
    return got;
}

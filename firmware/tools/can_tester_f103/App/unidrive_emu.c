/**
 * @file    unidrive_emu.c
 * @brief   UNIDRIVE V1 emulator, see unidrive_emu.h. Bare-metal, called from tester_poll().
 */
#include "unidrive_emu.h"
#include <stdlib.h>
#include <string.h>
#include "main.h"

#define NODES          4u
#define CPR            8192          /* encoder counts per wheel revolution (emulated) */
#define ACCEL          6             /* 0.1 rpm per ms = 600 rpm/s */
#define CMD_TIMEOUT_MS 100u
#define STATUS_MS      100u
#define DUTY_FULL_RPM  300           /* MODE 3: 100.00 % duty = 300.0 rpm free running */
#define PARAMS         16u

enum { ST_INIT = 0, ST_DISABLED = 1, ST_ENABLED = 2, ST_FAULT = 3, ST_ESTOP = 4 };
enum { F_CMD_TIMEOUT = 0x10, F_BAD_CRC = 0x40 };

typedef struct {
    bool     on;
    uint8_t  state, faults;
    int32_t  speed, target;          /* 0.1 rpm */
    int32_t  enc;                    /* emulated count; sent as the low 16 bits */
    int64_t  enc_frac;
    uint8_t  last_cmd_counter, status_counter;
    bool     have_cmd;               /* SPEED_CMD seen since enable: arms the command timeout */
    uint32_t last_cmd_ms, next_status_ms, mute_until_ms;
    uint32_t bad_crc_tx;             /* next N FEEDBACK frames go out with a wrong CRC */
    uint32_t rx_cmds, tx_fb, rx_bad;
    float    params[PARAMS];
} node_t;

static node_t   nodes[NODES];
static bool     timeout_enabled = true;
static uint32_t last_tick_ms;

/* CRC-8 SAE J1850: poly 0x1D, init 0xFF, xorout 0xFF (check "123456789" = 0x4B) */
static uint8_t crc8(const uint8_t *d, unsigned n)
{
    uint8_t c = 0xFF;
    while (n--) {
        c ^= *d++;
        for (int b = 0; b < 8; b++) { c = (uint8_t)((c & 0x80u) ? ((unsigned)c << 1) ^ 0x1Du : ((unsigned)c << 1)); }
    }
    return (uint8_t)(c ^ 0xFFu);
}

static bool muted(const node_t *n) { return (int32_t)(HAL_GetTick() - n->mute_until_ms) < 0; }

static void send_status(unsigned i, bool fault_event)
{
    node_t *n = &nodes[i];
    if (muted(n)) { return; }
    const uint16_t vbus = (uint16_t)(2400 + (int)(HAL_GetTick() / 100u % 7u) - 3);   /* 24.00 V +- a little */
    uint8_t d[8] = { n->state, n->faults, (uint8_t)vbus, (uint8_t)(vbus >> 8), 35, 0x80, n->status_counter++, 0 };
    d[7] = crc8(d, 7);
    tester_can_send((uint16_t)((fault_event ? 0x080u : 0x300u) + i + 1u), d, 8);
}

static void raise_fault(unsigned i, uint8_t bits)
{
    node_t *n = &nodes[i];
    const bool is_new = (n->faults & bits) != bits;
    n->faults |= bits;
    n->state = ST_FAULT;
    n->target = 0;
    if (is_new) {
        send_status(i, true);
        tester_printf("[emu %u] FAULT 0x%02X -> FAULT_EVENT 0x%03X\n", i + 1u, n->faults, 0x081u + i);
    }
}

static void send_boot(unsigned i)
{
    const uint8_t d[4] = { 'E', 'M', 1, 0 };   /* "EM" v1.0: marks the emulator */
    tester_can_send((uint16_t)(0x701u + i), d, 4);
}

static void node_on(unsigned i, bool on)
{
    node_t *n = &nodes[i];
    if (on && !n->on) {
        float keep[PARAMS];
        memcpy(keep, n->params, sizeof(keep));
        memset(n, 0, sizeof(*n));
        memcpy(n->params, keep, sizeof(keep));
        n->on = true;
        n->state = ST_DISABLED;
        n->next_status_ms = HAL_GetTick() + 20u * i;   /* spread the 4 STATUS frames */
        send_boot(i);
    } else if (!on) {
        n->on = false;
    }
}

static void on_speed_cmd(unsigned i, const uint8_t *d, uint8_t dlc)
{
    node_t *n = &nodes[i];
    if (dlc != 8u || crc8(d, 7) != d[7]) {
        n->rx_bad++;
        raise_fault(i, F_BAD_CRC);
        return;
    }
    const int16_t setpoint = (int16_t)(d[0] | (d[1] << 8));
    const uint8_t mode = d[2], counter = d[3], flags = d[6];
    if (n->have_cmd && counter == n->last_cmd_counter) {
        n->rx_bad++;
        raise_fault(i, F_BAD_CRC);                    /* frozen counter */
    }
    n->have_cmd = true;
    n->last_cmd_counter = counter;
    n->last_cmd_ms = HAL_GetTick();
    n->rx_cmds++;
    if (flags & 0x01u) { n->enc = 0; n->enc_frac = 0; }

    if (n->state == ST_ENABLED) {
        if (mode == 2u)      { n->target = setpoint; }
        else if (mode == 3u) { n->target = (int32_t)setpoint * DUTY_FULL_RPM / 1000; }   /* 0.01 % -> 0.1 rpm */
        else                 { n->target = 0; }       /* coast / brake */
    } else {
        n->target = 0;
    }
    if (muted(n)) { return; }

    const int16_t cur = (int16_t)(n->speed / 10 + (n->target - n->speed) / 20);   /* 10 mA, made up */
    const int16_t enc16 = (int16_t)(uint16_t)n->enc;
    uint8_t f[8] = { (uint8_t)n->speed, (uint8_t)(n->speed >> 8), (uint8_t)cur, (uint8_t)((uint16_t)cur >> 8),
                     (uint8_t)enc16, (uint8_t)((uint16_t)enc16 >> 8), counter, 0 };
    f[7] = crc8(f, 7);
    if (n->bad_crc_tx) { f[7] ^= 0x5Au; n->bad_crc_tx--; }
    if (tester_can_send((uint16_t)(0x281u + i), f, 8)) { n->tx_fb++; }
}

static void on_control(const uint8_t *d, uint8_t dlc)
{
    if (dlc < 2u) { return; }
    for (unsigned i = 0; i < NODES; i++) {
        node_t *n = &nodes[i];
        if (!n->on || (d[1] != 0u && d[1] != i + 1u)) { continue; }
        const uint8_t before = n->state;
        switch (d[0]) {
        case 0x01: if (n->state == ST_DISABLED) { n->state = ST_ENABLED; n->have_cmd = false; } break;
        case 0x02: if (n->state == ST_ENABLED)  { n->state = ST_DISABLED; n->target = 0; } break;
        case 0x80: n->state = ST_ESTOP; n->target = 0; n->speed = 0; break;    /* halts at once */
        case 0x81: if (n->state == ST_FAULT || n->state == ST_ESTOP) { n->state = ST_DISABLED; n->faults = 0; } break;
        default: break;
        }
        if (n->state != before) {
            tester_printf("[emu %u] CONTROL 0x%02X: state %u -> %u\n", i + 1u, d[0], before, n->state);
            send_status(i, false);
        }
    }
}

static void on_param(unsigned i, const uint8_t *d, uint8_t dlc)
{
    node_t *n = &nodes[i];
    if (dlc != 8u || muted(n)) { return; }
    const uint16_t idx = (uint16_t)(d[1] | (d[2] << 8));
    uint8_t r[8] = { (uint8_t)(d[0] | 0x80u), d[1], d[2], 0, 0, 0, 0, 0 };
    uint32_t v = 0;
    if ((d[0] == 0x01u || d[0] == 0x02u) && idx < PARAMS) {
        if (d[0] == 0x02u) { memcpy(&n->params[idx], &d[4], 4); }
        memcpy(&v, &n->params[idx], 4);
    } else if (d[0] == 0x03u) {
        v = 0;                                          /* "saved" */
    } else {
        r[0] = 0xFF;
        v = (idx >= PARAMS) ? 1u : 2u;                  /* 1 bad index, 2 bad op */
    }
    memcpy(&r[4], &v, 4);
    tester_can_send((uint16_t)(0x581u + i), r, 8);
}

bool emu_on_frame(uint32_t id, const uint8_t *data, uint8_t dlc)
{
    if (id == 0x000u) { on_control(data, dlc); return emu_any_active(); }
    const uint32_t func = id & 0x780u, node = id & 0x7Fu;
    if (node < 1u || node > NODES || !nodes[node - 1u].on) { return false; }
    if (func == 0x200u) { on_speed_cmd(node - 1u, data, dlc); return true; }
    if (func == 0x600u) { on_param(node - 1u, data, dlc);     return true; }
    return false;
}

void emu_poll(void)
{
    const uint32_t now = HAL_GetTick();
    while ((int32_t)(now - last_tick_ms) > 0) {        /* catch up 1 ms steps */
        last_tick_ms++;
        for (unsigned i = 0; i < NODES; i++) {
            node_t *n = &nodes[i];
            if (!n->on) { continue; }
            if (n->speed < n->target)      { n->speed = (n->target - n->speed > ACCEL) ? n->speed + ACCEL : n->target; }
            else if (n->speed > n->target) { n->speed = (n->speed - n->target > ACCEL) ? n->speed - ACCEL : n->target; }
            n->enc_frac += (int64_t)n->speed * CPR;     /* counts = 0.1 rpm * CPR / 600000 per ms */
            n->enc += (int32_t)(n->enc_frac / 600000);
            n->enc_frac %= 600000;
        }
    }
    for (unsigned i = 0; i < NODES; i++) {
        node_t *n = &nodes[i];
        if (!n->on) { continue; }
        if (timeout_enabled && n->state == ST_ENABLED && n->have_cmd && now - n->last_cmd_ms > CMD_TIMEOUT_MS) {
            raise_fault(i, F_CMD_TIMEOUT);
        }
        if ((int32_t)(now - n->next_status_ms) >= 0) {
            n->next_status_ms += STATUS_MS;
            if ((int32_t)(now - n->next_status_ms) > 0) { n->next_status_ms = now + STATUS_MS; }
            send_status(i, false);
        }
    }
}

bool emu_any_active(void)
{
    for (unsigned i = 0; i < NODES; i++) { if (nodes[i].on) { return true; } }
    return false;
}

static void print_table(void)
{
    static const char *const st[] = { "init", "disabled", "enabled", "FAULT", "ESTOP" };
    tester_printf("emu: command timeout %s. n on state    faults speed(0.1rpm) target  enc16  cmds  fb  bad\n",
                  timeout_enabled ? "on" : "off");
    for (unsigned i = 0; i < NODES; i++) {
        const node_t *n = &nodes[i];
        tester_printf("     %u %-3s %-8s 0x%02X   %7ld %7ld %6d %5lu %5lu %4lu%s\n", i + 1u, n->on ? "on" : "off",
                      st[n->state < 5u ? n->state : 0], n->faults, (long)n->speed, (long)n->target,
                      (int)(int16_t)(uint16_t)n->enc, (unsigned long)n->rx_cmds, (unsigned long)n->tx_fb,
                      (unsigned long)n->rx_bad, muted(n) ? " (muted)" : "");
    }
}

void emu_command(int argc, char **argv)
{
    if (argc < 2) { print_table(); return; }
    if (strcmp(argv[1], "timeout") == 0 && argc >= 3) {
        timeout_enabled = strcmp(argv[2], "on") == 0;
        tester_printf("emu command timeout %s\n", timeout_enabled ? "on" : "off");
        return;
    }
    const int node = atoi(argv[1]);
    if (node < 0 || node > (int)NODES || argc < 3) {
        tester_printf("usage: emu | emu <n 0-4> on|off | emu <n> fault <hex> | emu <n> badcrc [k]\n"
                      "       emu <n> mute <ms> | emu <n> boot | emu timeout on|off\n");
        return;
    }
    for (unsigned i = 0; i < NODES; i++) {
        if (node != 0 && (unsigned)node != i + 1u) { continue; }
        node_t *n = &nodes[i];
        if (strcmp(argv[2], "on") == 0)          { node_on(i, true); }
        else if (strcmp(argv[2], "off") == 0)    { node_on(i, false); }
        else if (!n->on)                         { tester_printf("node %u is off\n", i + 1u); continue; }
        else if (strcmp(argv[2], "fault") == 0)  { raise_fault(i, (uint8_t)strtoul(argc >= 4 ? argv[3] : "1", NULL, 16)); }
        else if (strcmp(argv[2], "badcrc") == 0) { n->bad_crc_tx = (argc >= 4) ? strtoul(argv[3], NULL, 10) : 1u; }
        else if (strcmp(argv[2], "mute") == 0)   { n->mute_until_ms = HAL_GetTick() + ((argc >= 4) ? strtoul(argv[3], NULL, 10) : 500u); }
        else if (strcmp(argv[2], "boot") == 0)   { send_boot(i); }
        else { tester_printf("unknown emu action '%s'\n", argv[2]); return; }
    }
    print_table();
}

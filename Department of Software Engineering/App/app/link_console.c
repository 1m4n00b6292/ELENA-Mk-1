/**
 * @file    link_console.c
 * @brief   L4 console commands, see link_console.h.
 */
#include "link_console.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "bsp.h"
#include "uart_dma.h"
#include "spi_link.h"
#include "spi_proto.h"
#include "params.h"
#include "link_app.h"
#include "control_task.h"

static bool monitor;
static uint32_t stream_ms, stream_last;

void link_console_help(void)
{
    uart_puts("  link [clear|raw|pins]     SPI link to the Pi: counters, turnaround, DRDY; raw = last frames in hex;\n"
              "                            pins = count edges on NSS/SCK/MOSI/MISO for 1 s (run Pi 'poll -r 0')\n"
              "  linkmon                   toggle printing every SPI frame (type, seq, ack)\n"
              "  status                    what the next TELEMETRY frame reports (state, faults, wheels, IMU)\n"
              "  param [list]              all parameters with range, default and unit\n"
              "  param get <id|name>\n"
              "  param set <id|name> <value>   RAM only until 'param save'\n"
              "  protect                   protection limits and live values: uvlo, ovp, ocp, ocp_time, otp_drv, otp_mot\n"
              "  protect <name> <value|off>    set one and save it, e.g. protect uvlo 21.5\n"
              "  param save | defaults     write to flash | load defaults into RAM\n"
              "L5 control:\n"
              "  arm | disarm              motors may move only while ARMED (console must own motion: ctl uart)\n"
              "  estop | clear [hexmask]   e-stop (works from any link); clear latched faults whose cause is gone\n"
              "  drive <vx mm/s> <wz mrad/s> [s]   twist; repeated every 50 ms for s seconds (any key stops)\n"
              "  wheel <n 0-4> <rpm> [s]   wheel speed, bypasses kinematics (n 0 = all fitted)\n"
              "  wheels <rpm1> <rpm2> <rpm3> <rpm4> [s]   a different speed for each wheel\n"
              "  drvset [all|none|<n> ...] which drivers are fitted, e.g. drvset 1 2 (saved; not all = TEST MODE)\n"
              "  ctl [spi|uart]            which link owns ARM and motion (only while not ARMED)\n"
              "  stream <hz>               CSV line: t,state,faults,vx,wz,rpm1..4,pos1..4,vbus,tilt (0 = off)\n");
}

/* nano printf has no %f */
static void fmt_f(char *buf, size_t n, float v)
{
    const float a = v < 0 ? -v : v;
    const char *sign = v < 0 ? "-" : "";
    if (a >= 1e7f) { snprintf(buf, n, "%s%lde%d", sign, (long)(a / 1e6f), 6); return; }
    const int32_t x = (int32_t)(a * 1000.0f + 0.5f);
    if (x % 1000 == 0) { snprintf(buf, n, "%s%ld", sign, (long)(x / 1000)); }
    else { snprintf(buf, n, "%s%ld.%03ld", sign, (long)(x / 1000), (long)(x % 1000)); }
}

static void hexdump(const char *label, const uint8_t *b)
{
    uart_printf("%s", label);
    for (unsigned i = 0; i < SP_FRAME_LEN; i++) {
        if (i && (i % 16u) == 0u) { uart_puts("\n    "); }
        uart_printf("%02X ", b[i]);
    }
    uart_puts("\n");
}

/* ---------------------------------------------------------------- fitted drivers */
#define ALL_DRIVERS  0x0Fu

/* " 1 2" for mask 0x03, " none" for 0 */
static void print_nodes(unsigned mask)
{
    for (unsigned n = 1; n <= 4u; n++) {
        if (mask & (1u << (n - 1u))) { uart_printf(" %u", n); }
    }
    if (mask == 0u) { uart_puts(" none"); }
}

static void print_test_mode(unsigned mask)
{
    if (mask == ALL_DRIVERS) { return; }
    unsigned count = 0;
    for (unsigned n = 0; n < 4u; n++) { count += (mask >> n) & 1u; }
    uart_printf("*** TEST MODE: %u of 4 drivers fitted:", count);
    print_nodes(mask);
    uart_puts(". 'drvset all' before using the robot ***\n");
}

void link_console_boot_notice(void) { print_test_mode((unsigned)param_get(P_DRV_FITTED)); }

static void save_one(param_id_t id, float value)
{
    if (params_save_one(id, value)) { uart_puts("saved\n"); }
    else if (params_invalid()) {
        uart_puts("set, but NOT saved: no valid parameter block in flash. Check 'param list', then 'param save'\n");
    } else { uart_puts("set, but the flash write FAILED: it is lost at the next reboot\n"); }
}

static uint8_t fitted_now(void)
{
    ctl_snap_t c;
    control_snapshot(&c);
    return c.drv_fitted;
}

static void cmd_drvset(int argc, char **argv)
{
    unsigned mask = 0;
    if (argc >= 2) {
        if (argc == 2 && strcmp(argv[1], "all") == 0) { mask = ALL_DRIVERS; }
        else if (argc == 2 && strcmp(argv[1], "none") == 0) { mask = 0; }
        else {
            for (int i = 1; i < argc; i++) {
                if (argv[i][0] < '1' || argv[i][0] > '4' || argv[i][1] != '\0') {
                    uart_puts("usage: drvset [all | none | <n 1-4> ...], e.g. drvset 1 2\n");
                    return;
                }
                mask |= 1u << (unsigned)(argv[i][0] - '1');
            }
        }
        if (control_is_armed()) { uart_puts("refused while ARMED, disarm first\n"); return; }
        save_one(P_DRV_FITTED, (float)mask);
        vTaskDelay(pdMS_TO_TICKS(400));                /* an added driver has 300 ms to answer */
    }
    ctl_snap_t c;
    control_snapshot(&c);
    uart_puts("fitted:");
    print_nodes(c.drv_fitted);
    uart_puts(", on the bus:");
    print_nodes(c.drv_online);
    uart_puts("\n");
    if (argc >= 2 && c.drv_fitted != mask) { uart_puts("the new set takes effect once the wheels have stopped\n"); }
    if (c.drv_fitted & ~c.drv_online & ALL_DRIVERS) {
        uart_puts("fitted but not answering:");
        print_nodes(c.drv_fitted & ~c.drv_online & ALL_DRIVERS);
        uart_puts("\n");
    }
    if (c.drv_online & ~c.drv_fitted & ALL_DRIVERS) {
        uart_puts("on the bus but not selected, gets no commands:");
        print_nodes(c.drv_online & ~c.drv_fitted & ALL_DRIVERS);
        uart_puts("\n");
    }
    if (c.drv_fitted != 0u && !ctl_can_twist(c.drv_fitted)) {
        uart_puts("'drive' needs a left (1 or 3) and a right (2 or 4) driver. Use 'wheel' or 'wheels'.\n");
    }
    print_test_mode(c.drv_fitted);
    if (c.state == CTL_ST_FAULT) { uart_puts("state FAULT: type 'clear' before 'arm'\n"); }
}

/* ---------------------------------------------------------------- link */
static void cmd_link(int argc, char **argv)
{
    if (argc >= 2 && strcmp(argv[1], "clear") == 0) { spi_link_clear_stats(); uart_puts("link counters cleared\n"); return; }
    if (argc >= 2 && strcmp(argv[1], "raw") == 0) {
        uint8_t b[SP_FRAME_LEN];
        spi_link_last_rx(b); hexdump("rx: ", b);
        spi_link_last_tx(b); hexdump("tx: ", b);
        return;
    }
    if (argc >= 2 && strcmp(argv[1], "pins") == 0) {
        uart_puts("sampling PA4..PA7 for 1 s, the console is paused...\n");
        uart_flush(pdMS_TO_TICKS(100));
        uint32_t e[4];
        vTaskSuspendAll();                             /* nothing else may run while we sample */
        spi_link_pin_probe(1000, e);
        (void)xTaskResumeAll();
        uart_printf("edges in 1 s: NSS(PA4) %lu, SCK(PA5) %lu, MOSI(PA7) %lu, MISO(PA6) %lu\n",
                    (unsigned long)e[0], (unsigned long)e[1], (unsigned long)e[2], (unsigned long)e[3]);
        uart_puts("SCK 0 while NSS counts = the clock does not reach PA5.\n");
        return;
    }
    spi_link_stats_t s;
    spi_link_get_stats(&s);
    const uint32_t ago = spi_link_ms_since_valid();
    uart_printf("transfers %lu, valid %lu, short %lu | bad crc %lu, unknown type %lu, bad len %lu, bad key %lu, refused %lu\n",
                (unsigned long)s.transfers, (unsigned long)s.frames_ok, (unsigned long)s.short_xfers,
                (unsigned long)s.bad_crc, (unsigned long)s.unknown_type, (unsigned long)s.bad_len,
                (unsigned long)s.bad_key, (unsigned long)s.refused);
    uart_printf("param replies %lu, re-arm fails %lu, turnaround last %lu us max %lu us\n",
                (unsigned long)s.param_replies, (unsigned long)s.rearm_fails,
                (unsigned long)s.turnaround_last_us, (unsigned long)s.turnaround_max_us);
    uart_printf("turnaround worst case by step: wake %lu, wait for SPI done %lu, handle + build %lu, re-arm DMA %lu us\n",
                (unsigned long)s.t_wake_max, (unsigned long)s.t_wait_max, (unsigned long)s.t_build_max,
                (unsigned long)s.t_arm_max);
    if (s.short_xfers) {
        const uint32_t sr = s.short_sr;
        uart_printf("last short: SR 0x%08lX (CTSIZE %lu, RXPLVL %lu%s%s%s%s%s), SPE %lu, DMA left rx %u tx %u\n",
                    (unsigned long)sr, (unsigned long)(sr >> 16), (unsigned long)((sr >> 13) & 3u),
                    (sr & SPI_SR_EOT) ? " EOT" : "", (sr & SPI_SR_UDR) ? " UDR" : "", (sr & SPI_SR_OVR) ? " OVR" : "",
                    (sr & SPI_SR_MODF) ? " MODF" : "", (sr & SPI_SR_TIFRE) ? " TIFRE" : "",
                    (unsigned long)(s.short_cr1 & SPI_CR1_SPE), s.short_rx_left, s.short_tx_left);
    }
    if (ago == UINT32_MAX) { uart_puts("last valid frame: never"); }
    else                   { uart_printf("last valid frame %lu ms ago", (unsigned long)ago); }
    uart_printf(", DRDY %s, NSS %s\n",
                HAL_GPIO_ReadPin(SPI1_DRDY_GPIO_Port, SPI1_DRDY_Pin) ? "high (frame ready)" : "low",
                (GPIOA->IDR & GPIO_PIN_4) ? "high" : "LOW (Pi is selecting us)");
}

static void stream_poll(void);

void link_console_poll(void)
{
    stream_poll();
    if (!monitor) { return; }
    spi_link_log_t e;
    uint32_t lost;
    for (unsigned k = 0; k < 8u && spi_link_log_next(&e, &lost); k++) {
        if (lost) { uart_printf("  (%lu frames not shown)\n", (unsigned long)lost); }
        if (e.type == 0xFFu) { uart_printf("%8lu  ----------- SHORT transfer\n", (unsigned long)e.t_ms); continue; }
        uart_printf("%8lu  %-12s seq %3u len %2u  %s\n", (unsigned long)e.t_ms, sp_type_name(e.type),
                    e.seq, e.len, sp_ack_name(e.ack));
    }
}

/* ---------------------------------------------------------------- status */
static void print_faults(uint32_t f)
{
    uart_printf("faults 0x%08lX", (unsigned long)f);
    for (unsigned b = 0; b < 32u; b++) {
        if (f & (1u << b)) { uart_printf(" %s", ctl_fault_name(b)); }
    }
    uart_puts("\n");
}

static void cmd_status(void)
{
    static const char *const modes[] = { "coast", "brake", "speed", "duty" };
    sp_telemetry_t t;
    ctl_snap_t c;
    link_app_snapshot(&t);
    control_snapshot(&c);
    uart_printf("state %s, motion owned by %s, drivers online 0x%X, ", ctl_state_name(t.state),
                c.owner == CTL_SRC_SPI ? "SPI (Pi)" : "UART (console)", t.drv_online);
    print_faults(t.faults);
    print_test_mode(c.drv_fitted);
    char vx[16], wz[16], tl[16];
    fmt_f(vx, sizeof(vx), c.vx_mm_s);
    fmt_f(wz, sizeof(wz), c.wz_rad_s * 1000.0f);
    fmt_f(tl, sizeof(tl), c.tilt_deg);
    uart_printf("  output: mode %s, twist vx %s mm/s wz %s mrad/s, setpoints %d %d %d %d (0.1 rpm), tilt %s deg\n",
                c.mode < 4 ? modes[c.mode] : "?", vx, wz, c.setpoint[0], c.setpoint[1], c.setpoint[2], c.setpoint[3], tl);
    for (unsigned n = 0; n < 4u; n++) {
        char spd[16];
        fmt_f(spd, sizeof(spd), (float)t.wheel_spd[n] / 10.0f);
        uart_printf("  wheel %u: %s rpm, pos %ld, |I| %u.%u A\n", n + 1u, spd, (long)t.wheel_pos[n],
                    t.motor_i[n] / 10u, t.motor_i[n] % 10u);
    }
    char vb[16], tc[16];
    fmt_f(vb, sizeof(vb), (float)t.vbus / 100.0f);
    fmt_f(tc, sizeof(tc), (float)t.imu_temp / 100.0f);
    uart_printf("  vbus %s V, imu acc %d %d %d gyr %d %d %d (raw), temp %s C, control step max %lu us\n", vb,
                t.acc[0], t.acc[1], t.acc[2], t.gyr[0], t.gyr[1], t.gyr[2], tc, (unsigned long)c.step_us_max);
}

/* ---------------------------------------------------------------- L5 control */
static bool any_key(void)
{
    char c;
    if (uart_read(&c, 1, 0) == 0u) { return false; }
    while (uart_read(&c, 1, pdMS_TO_TICKS(30)) > 0u) { }    /* throw the rest of the line away */
    return true;
}

static void cmd_arm(bool arm)
{
    const ctl_arm_why_t w = control_arm(CTL_SRC_UART, arm);
    if (w == ARM_OK) {
        uart_printf("%s\n", arm ? "ARMED" : "disarming (ramp to zero, then disable)");
        if (arm) { print_test_mode(fitted_now()); }
    }
    else             { uart_printf("ARM refused: %s\n", ctl_arm_why_name(w)); }
}

static void cmd_clear(int argc, char **argv)
{
    const uint32_t mask = argc >= 2 ? (uint32_t)strtoul(argv[1], NULL, 16) : 0xFFFFFFFFu;
    (void)control_clear(mask);
    vTaskDelay(pdMS_TO_TICKS(30));                     /* let the control task run a step */
    ctl_snap_t c;
    control_snapshot(&c);
    uart_printf("clear sent, state %s, ", ctl_state_name(c.state));
    print_faults(c.faults);
}

/* Repeats @p send every 50 ms for @p seconds (0 = once). */
static void repeat(ctl_result_t (*send)(void), unsigned seconds)
{
    if (send() != CTL_OK) { uart_puts("refused: not ARMED, or the console does not own motion (ctl uart)\n"); return; }
    if (seconds == 0u) { uart_puts("ok (held for cmd_stale ms)\n"); return; }
    uart_printf("running %u s, any key stops\n", seconds);
    const uint32_t t0 = time_ms();
    while (time_ms() - t0 < seconds * 1000u) {
        vTaskDelay(pdMS_TO_TICKS(50));
        if (any_key()) { uart_puts("stopped by key\n"); break; }
        if (send() != CTL_OK) { uart_puts("refused (no longer ARMED)\n"); break; }
    }
    uart_puts("done, ramping to zero\n");
}

static int16_t d_vx, d_wz;
static int16_t d_w[4];
static ctl_result_t send_twist(void)  { return control_twist(CTL_SRC_UART, d_vx, d_wz, 0); }
static ctl_result_t send_wheels(void) { return control_wheels(CTL_SRC_UART, d_w); }

static void cmd_drive(int argc, char **argv)
{
    if (argc < 3) { uart_puts("usage: drive <vx mm/s> <wz mrad/s> [seconds]\n"); return; }
    if (!ctl_can_twist(fitted_now())) {
        uart_puts("refused: 'drive' needs a left (1 or 3) and a right (2 or 4) driver, see 'drvset'\n");
        return;
    }
    d_vx = (int16_t)atoi(argv[1]);
    d_wz = (int16_t)atoi(argv[2]);
    repeat(send_twist, argc >= 4 ? (unsigned)atoi(argv[3]) : 0u);
}

/* rpm text -> 0.1 rpm. The control core clamps to max_wheel_rpm. */
static bool parse_rpm(const char *s, int16_t *out)
{
    char *end;
    const float v = strtof(s, &end) * 10.0f;
    if (end == s || *end || !(v >= -32767.0f && v <= 32767.0f)) {
        uart_printf("'%s' is not a valid rpm\n", s);
        return false;
    }
    *out = (int16_t)(v + (v < 0 ? -0.5f : 0.5f));
    return true;
}

static void cmd_wheels(int argc, char **argv)
{
    if (argc < 5) { uart_puts("usage: wheels <rpm1> <rpm2> <rpm3> <rpm4> [seconds]\n"); return; }
    const uint8_t fitted = fitted_now();
    int16_t w[4];
    for (int i = 0; i < 4; i++) {
        if (!parse_rpm(argv[i + 1], &w[i])) { return; }
        if (w[i] != 0 && !(fitted & (1u << i))) {
            uart_printf("refused: driver %d is not fitted, give it 0 (see 'drvset')\n", i + 1);
            return;
        }
    }
    memcpy(d_w, w, sizeof(d_w));
    repeat(send_wheels, argc >= 6 ? (unsigned)atoi(argv[5]) : 0u);
}

static void cmd_wheel(int argc, char **argv)
{
    if (argc < 3) { uart_puts("usage: wheel <n 0-4> <rpm> [seconds]\n"); return; }
    const int n = atoi(argv[1]);
    if (n < 0 || n > 4) { uart_puts("n must be 0 (all) or 1..4\n"); return; }
    if (n > 0 && !(fitted_now() & (1u << (n - 1)))) {
        uart_printf("refused: driver %d is not fitted, see 'drvset'\n", n);
        return;
    }
    int16_t v;
    if (!parse_rpm(argv[2], &v)) { return; }
    for (int i = 0; i < 4; i++) { d_w[i] = (n == 0 || n == i + 1) ? v : 0; }
    repeat(send_wheels, argc >= 4 ? (unsigned)atoi(argv[3]) : 0u);
}

static void cmd_ctl(int argc, char **argv)
{
    if (argc >= 2) {
        ctl_src_t o;
        if (strcmp(argv[1], "spi") == 0)       { o = CTL_SRC_SPI; }
        else if (strcmp(argv[1], "uart") == 0) { o = CTL_SRC_UART; }
        else { uart_puts("usage: ctl [spi|uart]\n"); return; }
        if (control_set_owner(o) != CTL_OK) { uart_puts("refused while ARMED, disarm first\n"); return; }
    }
    vTaskDelay(pdMS_TO_TICKS(20));
    ctl_snap_t c;
    control_snapshot(&c);
    uart_printf("motion owned by %s\n", c.owner == CTL_SRC_SPI ? "SPI (Pi)" : "UART (console)");
}

static void cmd_stream(int argc, char **argv)
{
    int hz = argc >= 2 ? atoi(argv[1]) : 10;
    if (hz < 0) { hz = 0; }
    if (hz > 50) { hz = 50; }
    stream_ms = hz ? 1000u / (uint32_t)hz : 0u;
    stream_last = time_ms();
    if (hz) { uart_puts("t_ms,state,faults,vx,wz_mrad,rpm1,rpm2,rpm3,rpm4,pos1,pos2,pos3,pos4,vbus,tilt\n"); }
    else    { uart_puts("stream off\n"); }
}

static void stream_poll(void)
{
    if (!stream_ms) { return; }
    const uint32_t now = time_ms();
    if (now - stream_last < stream_ms) { return; }
    stream_last = now;
    sp_telemetry_t t;
    ctl_snap_t c;
    link_app_snapshot(&t);
    control_snapshot(&c);
    char tl[16];
    fmt_f(tl, sizeof(tl), c.tilt_deg);
    uart_printf("%lu,%u,0x%lX,%d,%d,%d,%d,%d,%d,%ld,%ld,%ld,%ld,%u,%s\n", (unsigned long)now, t.state,
                (unsigned long)t.faults, (int)c.vx_mm_s, (int)(c.wz_rad_s * 1000.0f),
                t.wheel_spd[0], t.wheel_spd[1], t.wheel_spd[2], t.wheel_spd[3],
                (long)t.wheel_pos[0], (long)t.wheel_pos[1], (long)t.wheel_pos[2], (long)t.wheel_pos[3], t.vbus, tl);
}

/* ---------------------------------------------------------------- param */
static int find_param(const char *s)
{
    char *end;
    const long id = strtol(s, &end, 0);
    if (*s && *end == '\0') { return (id >= 0 && id < P_COUNT) ? (int)id : -1; }
    for (int i = 0; i < P_COUNT; i++) {
        if (strcmp(param_info((uint16_t)i)->name, s) == 0) { return i; }
    }
    return -1;
}

static void print_param(int i)
{
    const param_info_t *p = param_info((uint16_t)i);
    char v[20], d[20], lo[20], hi[20];
    fmt_f(v, sizeof(v), param_get((param_id_t)i));
    fmt_f(d, sizeof(d), p->def);
    fmt_f(lo, sizeof(lo), p->min);
    fmt_f(hi, sizeof(hi), p->max);
    uart_printf("  %2d %-15s %10s %-7s (default %s, range %s..%s)%s\n", i, p->name, v, p->unit, d, lo, hi,
                p->read_only ? " read-only" : "");
}

static void cmd_param(int argc, char **argv)
{
    static const char *const st[] = { "ok", "unknown id", "out of range", "read-only", "refused while armed" };
    const char *sub = argc >= 2 ? argv[1] : "list";
    if (strcmp(sub, "list") == 0) {
        uart_printf("parameters (flash block %s, saved %lu times)\n",
                    params_invalid() ? "MISSING/BAD, defaults in use" : "ok", (unsigned long)params_save_count());
        for (int i = 0; i < P_COUNT; i++) { print_param(i); }
    } else if (strcmp(sub, "get") == 0 && argc >= 3) {
        const int i = find_param(argv[2]);
        if (i < 0) { uart_puts("unknown parameter\n"); return; }
        print_param(i);
    } else if (strcmp(sub, "set") == 0 && argc >= 4) {
        const int i = find_param(argv[2]);
        if (i < 0) { uart_puts("unknown parameter\n"); return; }
        char *end;
        const float v = strtof(argv[3], &end);
        if (end == argv[3] || *end) { uart_puts("value is not a number\n"); return; }
        const prm_status_t s = control_is_armed() ? PRM_ARMED : param_set((uint16_t)i, v);
        uart_printf("set: %s\n", st[s]);
        print_param(i);
    } else if (strcmp(sub, "save") == 0) {
        if (control_is_armed()) { uart_puts("refused while armed\n"); return; }
        const uint32_t t0 = time_us();
        const bool ok = params_save();
        uart_printf("save %s in %lu us (block now saved %lu times)\n", ok ? "ok" : "FAILED",
                    (unsigned long)(time_us() - t0), (unsigned long)params_save_count());
    } else if (strcmp(sub, "defaults") == 0) {
        params_defaults();
        uart_puts("defaults loaded in RAM ('param save' to keep them)\n");
    } else {
        uart_puts("usage: param [list] | get <id|name> | set <id|name> <value> | save | defaults\n");
    }
}

/* ---------------------------------------------------------------- protection limits */
static const struct { const char *name; param_id_t id; const char *text; } prot[] = {
    { "uvlo",     P_VBUS_LOW_V,  "under-voltage, ramp down"      },
    { "ovp",      P_VBUS_HIGH_V, "over-voltage, brake"           },
    { "ocp",      P_OCP_A,       "over-current, any motor, brake" },
    { "ocp_time", P_OCP_TIME_MS, "... for this long"             },
    { "otp_drv",  P_OTP_DRV_C,   "driver too hot, ramp down"     },
    { "otp_mot",  P_OTP_MOT_C,   "motor too hot, ramp down"      },
};
#define PROT_COUNT  (sizeof(prot) / sizeof(prot[0]))

static void print_protect(void)
{
    ctl_snap_t c;
    control_snapshot(&c);
    for (unsigned k = 0; k < PROT_COUNT; k++) {
        const param_id_t id = prot[k].id;
        const float lim = param_get(id);
        char v[20], now[20] = "-";
        if (lim == 0.0f && id != P_OCP_TIME_MS) { strcpy(v, "off"); } else { fmt_f(v, sizeof(v), lim); }
        if ((id == P_VBUS_LOW_V || id == P_VBUS_HIGH_V) && c.vbus) { fmt_f(now, sizeof(now), (float)c.vbus / 100.0f); }
        if (id == P_OCP_A && c.drv_online) { fmt_f(now, sizeof(now), c.i_max_a); }
        if (id == P_OTP_DRV_C && c.t_drv_max_c > CTL_T_NONE) { fmt_f(now, sizeof(now), c.t_drv_max_c); }
        if (id == P_OTP_MOT_C && c.t_mot_max_c > CTL_T_NONE) { fmt_f(now, sizeof(now), c.t_mot_max_c); }
        uart_printf("  %-9s %8s %-5s now %8s   %s\n", prot[k].name, v, param_info((uint16_t)id)->unit, now, prot[k].text);
    }
}

static void cmd_protect(int argc, char **argv)
{
    if (argc == 1) { print_protect(); return; }
    unsigned k = 0;
    while (k < PROT_COUNT && strcmp(argv[1], prot[k].name) != 0) { k++; }
    if (argc != 3 || k == PROT_COUNT) {
        uart_puts("usage: protect | protect <uvlo|ovp|ocp|ocp_time|otp_drv|otp_mot> <value|off>\n");
        return;
    }
    const param_id_t id = prot[k].id;
    const param_info_t *p = param_info((uint16_t)id);
    float v = 0.0f;
    if (strcmp(argv[2], "off") != 0) {
        char *end;
        v = strtof(argv[2], &end);
        if (end == argv[2] || *end) { uart_puts("value is not a number\n"); return; }
    } else if (id == P_OCP_TIME_MS) { uart_puts("use 'protect ocp off'\n"); return; }
    if (!(v >= p->min && v <= p->max)) {
        uart_printf("out of range: %ld..%ld %s\n", (long)p->min, (long)p->max, p->unit);
        return;
    }
    const float low  = id == P_VBUS_LOW_V  ? v : param_get(P_VBUS_LOW_V);
    const float high = id == P_VBUS_HIGH_V ? v : param_get(P_VBUS_HIGH_V);
    if (high > 0.0f && low >= high) { uart_puts("refused: uvlo must be below ovp\n"); return; }
    if (control_is_armed()) { uart_puts("refused while ARMED, disarm first\n"); return; }
    save_one(id, v);
    print_protect();
}

bool link_console_execute(int argc, char **argv)
{
    if      (strcmp(argv[0], "link") == 0)    { cmd_link(argc, argv); }
    else if (strcmp(argv[0], "linkmon") == 0) { monitor = !monitor;
                                                uart_printf("link monitor %s\n", monitor ? "on" : "off"); }
    else if (strcmp(argv[0], "status") == 0)  { cmd_status(); }
    else if (strcmp(argv[0], "param") == 0)   { cmd_param(argc, argv); }
    else if (strcmp(argv[0], "protect") == 0) { cmd_protect(argc, argv); }
    else if (strcmp(argv[0], "arm") == 0)     { cmd_arm(true); }
    else if (strcmp(argv[0], "disarm") == 0)  { cmd_arm(false); }
    else if (strcmp(argv[0], "estop") == 0)   { (void)control_estop(); uart_puts("E-STOP sent to all drivers\n"); }
    else if (strcmp(argv[0], "clear") == 0)   { cmd_clear(argc, argv); }
    else if (strcmp(argv[0], "drive") == 0)   { cmd_drive(argc, argv); }
    else if (strcmp(argv[0], "wheel") == 0)   { cmd_wheel(argc, argv); }
    else if (strcmp(argv[0], "wheels") == 0)  { cmd_wheels(argc, argv); }
    else if (strcmp(argv[0], "drvset") == 0)  { cmd_drvset(argc, argv); }
    else if (strcmp(argv[0], "ctl") == 0)     { cmd_ctl(argc, argv); }
    else if (strcmp(argv[0], "stream") == 0)  { cmd_stream(argc, argv); }
    else { return false; }
    return true;
}

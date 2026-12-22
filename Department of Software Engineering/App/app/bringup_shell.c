/**
 * @file    bringup_shell.c
 * @brief   Minimal line shell for the L2 and L3 bench tests. Echoes what you type (proves UART RX DMA),
 *          pokes each bus driver directly, and drives the L3 device drivers (IMU, UNIDRIVE).
 *          Replaced by the L4 console.
 */
#include "bringup_shell.h"
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "FreeRTOS.h"
#include "task.h"
#include "bsp.h"
#include "can_bus.h"
#include "crc.h"
#include "selftest.h"
#include "spi_bus.h"
#include "uart_dma.h"
#include "config.h"
#include "main.h"
#include "icm42688.h"
#include "imu_task.h"
#include "unidrive.h"
#include "can_rx_task.h"
#include "status_led.h"
#include "link_console.h"
#include "control_task.h"

#define LINE_MAX  96u
#define ARGS_MAX  10u

static uint32_t stream_period_ms;   /* imustream: 0 = off */
static uint32_t stream_last_ms;

static void cmd_help(void)
{
    uart_puts("ELENA Mk1 console (L4)\n"
              "  help                      this list\n"
              "  stat                      driver counters, CAN error state, heap, uptime\n"
              "  top                       tasks, stack headroom, CPU use\n"
              "  imu [reset]               latest IMU sample in g / dps / C, and 1 kHz loop stats\n"
              "  imustream [hz]            print IMU samples continuously (default 10 Hz, 0 = off)\n"
              "  spi <cs 1-3> <hex bytes>  raw SPI3 transfer, prints what came back\n"
              "  cantx <id> [bytes]        send a standard frame, hex, e.g. cantx 201 40 06 02 37\n"
              "  canburst <n>              queue n frames at once to 0x201..0x204 (TX ring test)\n"
              "  canmon                    toggle printing received CAN frames\n"
              "  canping [count] [n]       send to 0x200+n, check the echo on 0x280+n (F103 echo mode)\n"
              "  drv [clear]               UNIDRIVE table: online, state, faults, speed, encoder, counters\n"
              "  drvspeed <n> <rpm> [s]    SPEED_CMD mode 2 at 100 Hz for s seconds (default 3), n 0 = all\n"
              "  drvduty <n> <%> [s]       SPEED_CMD mode 3 (open-loop duty) at 100 Hz\n"
              "  drvctl enable|disable|estop|clear [n]   CONTROL 0x000, n 0 or none = all\n"
              "  drvenc <n>                SPEED_CMD coast with the reset-encoder flag\n"
              "  drvparam <n> read <idx> | write <idx> <value> | save\n"
              "  canmode normal|silent|loop\n"
              "  canrecover                leave bus-off\n"
              "  crc <text>                CRC16 and CRC8 of the text\n"
              "  selftest                  run the boot self-test again\n"
              "  faults                    active faults and the LED_3 blink code of each\n"
              "  wdtstall                  hang the firmware on purpose: the IWDG must reset it\n"
              "  reboot\n"
              "L4 link to the Pi:\n");
    link_console_help();
}

static void cmd_stat(void)
{
    uart_stats_t u; spi_stats_t s; can_status_t c;
    uart_get_stats(&u);
    spi_bus_get_stats(&s);
    can_bus_get_status(&c);
    uart_printf("uptime %lu ms, heap free %u (min %u)\n", (unsigned long)time_ms(),
                (unsigned)xPortGetFreeHeapSize(), (unsigned)xPortGetMinimumEverFreeHeapSize());
    uart_printf("uart: tx %lu dropped %lu restarts %lu | rx %lu dropped %lu errors %lu restarts %lu\n",
                (unsigned long)u.tx_bytes, (unsigned long)u.tx_dropped, (unsigned long)u.tx_restarts,
                (unsigned long)u.rx_bytes, (unsigned long)u.rx_dropped, (unsigned long)u.rx_errors,
                (unsigned long)u.rx_restarts);
    uart_printf("      PB15 edges %lu, receiver %s\n", (unsigned long)uart_rx_pin_edges(),
                uart_rx_receiver_ok() ? "running" : "NOT RUNNING");
    uart_printf("spi3: xfers %lu errors %lu timeouts %lu\n",
                (unsigned long)s.xfers, (unsigned long)s.errors, (unsigned long)s.timeouts);
    uart_printf("can:  tx %lu dropped %lu | rx %lu dropped %lu hw-lost %lu\n",
                (unsigned long)c.tx_frames, (unsigned long)c.tx_dropped, (unsigned long)c.rx_frames,
                (unsigned long)c.rx_dropped, (unsigned long)c.rx_hw_lost);
    uart_printf("      TEC %u REC %u%s%s%s, bus-off count %lu, last error %u\n", c.tec, c.rec,
                c.bus_off ? " BUS-OFF" : "", c.error_passive ? " error-passive" : "",
                c.error_warning ? " warning" : "", (unsigned long)c.bus_off_count, c.last_error);
}

static void cmd_top(void)
{
    static char buf[640];
    uart_puts("name         state prio stack-free num\n");
    vTaskListTasks(buf, sizeof(buf));
    uart_puts(buf);
    uart_puts("name         time(us)        cpu\n");
    vTaskGetRunTimeStatistics(buf, sizeof(buf));
    uart_puts(buf);
}

/* Fixed-point print helpers: nano.specs printf has no %f. */
static void fmt_fixed(char *buf, size_t n, float v, unsigned decimals)
{
    static const int32_t pow10[] = { 1, 10, 100, 1000, 10000 };
    const int32_t scale = pow10[decimals > 4u ? 4u : decimals];
    int32_t x = (int32_t)(v * (float)scale + (v < 0 ? -0.5f : 0.5f));
    const char *sign = "";
    if (x < 0) { sign = "-"; x = -x; }
    char tmp[32];   /* big enough for any int32, then cut to the caller's size */
    if (decimals == 0u) { snprintf(tmp, sizeof(tmp), "%s%ld", sign, (long)x); }
    else { snprintf(tmp, sizeof(tmp), "%s%ld.%0*ld", sign, (long)(x / scale), (int)decimals, (long)(x % scale)); }
    strncpy(buf, tmp, n - 1u);
    buf[n - 1u] = '\0';
}

static void print_imu_sample(const icm_sample_t *s)
{
    const float ka = icm42688_acc_lsb_per_g(), kg = icm42688_gyr_lsb_per_dps();
    char a[3][12], g[3][12], t[12];
    for (int i = 0; i < 3; i++) {
        fmt_fixed(a[i], sizeof(a[i]), (float)s->acc[i] / ka, 3);
        fmt_fixed(g[i], sizeof(g[i]), (float)s->gyr[i] / kg, 2);
    }
    fmt_fixed(t, sizeof(t), icm42688_temp_c(s->temp), 2);
    uart_printf("%10lu us  acc g %7s %7s %7s  gyr dps %8s %8s %8s  T %s C\n", (unsigned long)s->t_us,
                a[0], a[1], a[2], g[0], g[1], g[2], t);
}

static void cmd_imu(int argc, char **argv)
{
    if (argc >= 2 && strcmp(argv[1], "reset") == 0) { imu_reset_stats(); uart_puts("IMU stats cleared\n"); return; }
    imu_stats_t st;
    icm_sample_t s;
    imu_get_stats(&st);
    static const char *const names[] = { "ok", "SPI error", "wrong WHO_AM_I", "no data" };
    uart_printf("IMU %s, last init: %s (%lu attempts)\n", st.ready ? "sampling" : "NOT READY",
                names[st.init_status], (unsigned long)st.init_attempts);
    if (imu_latest(&s)) {
        uart_printf("  raw acc %6d %6d %6d  gyr %6d %6d %6d  temp %d\n",
                    s.acc[0], s.acc[1], s.acc[2], s.gyr[0], s.gyr[1], s.gyr[2], s.temp);
        uart_puts("  ");
        print_imu_sample(&s);
    } else {
        uart_puts("  no sample in the last 10 ms\n");
    }
    uart_printf("  samples %lu, bus errors %lu, no-data %lu, late %lu, id-check fails %lu, lost %lu\n",
                (unsigned long)st.samples, (unsigned long)st.bus_errors, (unsigned long)st.nodata,
                (unsigned long)st.late, (unsigned long)st.id_errors, (unsigned long)st.lost);
    uart_printf("  loop period min %lu max %lu us, longest read %lu us\n",
                (unsigned long)(st.period_min_us == UINT32_MAX ? 0u : st.period_min_us),
                (unsigned long)st.period_max_us, (unsigned long)st.read_max_us);
}

static void cmd_imustream(int argc, char **argv)
{
    int hz = (argc >= 2) ? atoi(argv[1]) : 10;
    if (hz < 0) { hz = 0; }
    if (hz > 50) { hz = 50; }   /* 115200 baud fits about 100 lines/s; leave room */
    stream_period_ms = hz ? 1000u / (uint32_t)hz : 0u;
    stream_last_ms = time_ms();
    uart_printf("IMU stream %s", hz ? "on" : "off");
    if (hz) { uart_printf(" at %d Hz (type imustream 0 to stop)", hz); }
    uart_puts("\n");
}

static void stream_poll(void)
{
    if (stream_period_ms == 0u) { return; }
    const uint32_t now = time_ms();
    if (now - stream_last_ms < stream_period_ms) { return; }
    stream_last_ms += stream_period_ms;
    if (now - stream_last_ms > stream_period_ms) { stream_last_ms = now; }   /* fell behind */
    icm_sample_t s;
    if (imu_latest(&s)) { print_imu_sample(&s); }
    else                { uart_puts("IMU: no fresh sample\n"); }
}

/* ---- UNIDRIVE ------------------------------------------------------------------------------------ */

static bool parse_node(const char *arg, bool allow_all, uint8_t *node)
{
    const int n = atoi(arg);
    if (n < (allow_all ? 0 : 1) || n > (int)UD_NODES) {
        uart_printf("node must be %s1..4\n", allow_all ? "0 (all) or " : "");
        return false;
    }
    *node = (uint8_t)n;
    return true;
}

static void cmd_drv(int argc, char **argv)
{
    if (argc >= 2 && strcmp(argv[1], "clear") == 0) { unidrive_clear_stats(0); uart_puts("driver counters cleared\n"); return; }
    uart_puts("n online state    faults  vbus V  Tdrv Tmot  speed rpm  cur A    enc pos     fb-age st-age\n");
    for (uint8_t i = 1; i <= UD_NODES; i++) {
        ud_node_t d;
        unidrive_get(i, &d);
        char vb[10] = "-", sp[12] = "-", cu[10] = "-", tm[6] = "-", fa[10] = "-", sa[10] = "-";
        const char *state = "-";
        char faults[6] = "-", td[6] = "-";
        if (d.have_status) {
            state = ud_state_name(d.status.state);
            snprintf(faults, sizeof(faults), "0x%02X", d.status.faults);
            fmt_fixed(vb, sizeof(vb), (float)d.status.vbus / 100.0f, 2);
            snprintf(td, sizeof(td), "%d", d.status.t_drv);
            if (d.status.t_mot != UD_T_MOT_NONE) { snprintf(tm, sizeof(tm), "%d", d.status.t_mot); }
            snprintf(sa, sizeof(sa), "%lu", (unsigned long)(d.status_age_ms > 99999u ? 99999u : d.status_age_ms));
        }
        if (d.have_fb) {
            fmt_fixed(sp, sizeof(sp), (float)d.fb.speed / 10.0f, 1);
            fmt_fixed(cu, sizeof(cu), (float)d.fb.current / 100.0f, 2);
            snprintf(fa, sizeof(fa), "%lu", (unsigned long)(d.fb_age_ms > 99999u ? 99999u : d.fb_age_ms));
        }
        uart_printf("%u %-6s %-8s %-7s %-7s %-4s %-4s %9s %7s %10ld %8s %6s\n", i, d.online ? "yes" : "no",
                    state, faults, vb, td, tm, sp, cu, (long)d.enc_pos, fa, sa);
    }
    uart_puts("n  tx-cmd refused | rx-fb  status fault-ev boot param | crc-err dlc-err stale echo-lag | boot ver\n");
    for (uint8_t i = 1; i <= UD_NODES; i++) {
        ud_node_t d;
        unidrive_get(i, &d);
        uart_printf("%u %7lu %7lu | %6lu %6lu %8lu %4lu %5lu | %7lu %7lu %5lu %8lu | ", i,
                    (unsigned long)d.tx_speed_cmds, (unsigned long)d.tx_refused, (unsigned long)d.rx_feedback,
                    (unsigned long)d.rx_status, (unsigned long)d.rx_fault_events, (unsigned long)d.rx_boot,
                    (unsigned long)d.rx_param, (unsigned long)d.crc_errors, (unsigned long)d.dlc_errors,
                    (unsigned long)d.status_stale, (unsigned long)d.echo_lag);
        if (d.have_boot) {
            uart_printf("%02X %02X %02X %02X\n", (unsigned)(d.boot_version & 0xFFu), (unsigned)((d.boot_version >> 8) & 0xFFu),
                        (unsigned)((d.boot_version >> 16) & 0xFFu), (unsigned)(d.boot_version >> 24));
        } else {
            uart_puts("-\n");
        }
    }
    if (canrx_unknown_frames()) {
        uart_printf("frames from unknown IDs: %lu\n", (unsigned long)canrx_unknown_frames());
    }
}

/* A key stops a running test. Everything typed until Enter is thrown away, so "top" typed during a run
 * stops it instead of running "op" afterwards. */
static bool key_pressed(void)
{
    char c;
    if (uart_read(&c, 1, 0) == 0u) { return false; }
    const TickType_t start = xTaskGetTickCount();
    while (c != '\r' && c != '\n' && (xTaskGetTickCount() - start) < pdMS_TO_TICKS(2000)) {
        if (uart_read(&c, 1, pdMS_TO_TICKS(50)) == 0u) { c = 0; }
    }
    while (uart_read(&c, 1, pdMS_TO_TICKS(20)) > 0u) { }   /* the \n of \r\n */
    return true;
}

/* Sends SPEED_CMD to one node or all at 100 Hz, like the L5 control task will. Any key stops early.
 * Ends with 20 coast frames (200 ms) so the drivers see a clean stop instead of a command timeout. */
static void run_speed(uint8_t node, ud_mode_t mode, int16_t setpoint, uint32_t seconds)
{
    const uint32_t frames = seconds * 100u;
    uint32_t sent = 0, refused = 0, i;
    uart_printf("SPEED_CMD mode %u setpoint %d to node %s%u for %lu s at 100 Hz, any key stops\n",
                (unsigned)mode, setpoint, node ? "" : "all/", (unsigned)node, (unsigned long)seconds);
    TickType_t last = xTaskGetTickCount();
    for (i = 0; i < frames + 20u; i++) {
        const bool stopping = i >= frames;
        for (uint8_t n = 1; n <= UD_NODES; n++) {
            if (node != 0u && n != node) { continue; }
            if (unidrive_send_speed(n, stopping ? UD_MODE_COAST : mode, stopping ? 0 : setpoint, 0, 0)) { sent++; }
            else { refused++; }
        }
        if (!stopping && (i % 50u) == 49u) {        /* twice a second, show what came back */
            for (uint8_t n = 1; n <= UD_NODES; n++) {
                if (node != 0u && n != node) { continue; }
                ud_node_t d;
                unidrive_get(n, &d);
                char sp[12] = "-";
                if (d.have_fb) { fmt_fixed(sp, sizeof(sp), (float)d.fb.speed / 10.0f, 1); }
                uart_printf("  t %4lu ms  node %u  speed %7s rpm  enc %8ld  echo %3u/%3u  fb-age %lu ms\n",
                            (unsigned long)(i * 10u + 10u), n, sp, (long)d.enc_pos, d.fb.counter, d.tx_counter,
                            (unsigned long)(d.fb_age_ms > 99999u ? 99999u : d.fb_age_ms));
            }
        }
        if (!stopping && key_pressed()) {
            uart_puts("stopped by key (that input line was discarded)\n");
            if (frames > i + 1u) { i = frames - 1u; }
        }
        vTaskDelayUntil(&last, pdMS_TO_TICKS(10));
    }
    uart_printf("done: %lu frames queued, %lu refused. 'drv' shows the counters.\n",
                (unsigned long)sent, (unsigned long)refused);
}

static void cmd_drvspeed(int argc, char **argv, ud_mode_t mode)
{
    uint8_t node;
    if (argc < 3) {
        uart_puts(mode == UD_MODE_SPEED ? "usage: drvspeed <n 0-4> <rpm> [seconds]\n"
                                        : "usage: drvduty <n 0-4> <percent> [seconds]\n");
        return;
    }
    if (!parse_node(argv[1], true, &node)) { return; }
    const float v = strtof(argv[2], NULL);
    const float scaled = (mode == UD_MODE_SPEED) ? v * 10.0f : v * 100.0f;   /* 0.1 rpm or 0.01 % */
    const float lim = (mode == UD_MODE_SPEED) ? 32767.0f : 10000.0f;
    if (scaled > lim || scaled < -lim) { uart_puts("value out of range\n"); return; }
    int s = (argc >= 4) ? atoi(argv[3]) : 3;
    if (s < 1) { s = 1; }
    if (s > 600) { s = 600; }
    run_speed(node, mode, (int16_t)(scaled + (scaled < 0 ? -0.5f : 0.5f)), (uint32_t)s);
}

static void cmd_drvctl(int argc, char **argv)
{
    uint8_t cmd, node = 0;
    if (argc < 2) { uart_puts("usage: drvctl enable|disable|estop|clear [n]\n"); return; }
    if      (strcmp(argv[1], "enable") == 0)  { cmd = UD_CTL_ENABLE; }
    else if (strcmp(argv[1], "disable") == 0) { cmd = UD_CTL_DISABLE; }
    else if (strcmp(argv[1], "estop") == 0)   { cmd = UD_CTL_ESTOP; }
    else if (strcmp(argv[1], "clear") == 0)   { cmd = UD_CTL_CLEAR; }
    else { uart_puts("unknown command\n"); return; }
    if (argc >= 3 && !parse_node(argv[2], true, &node)) { return; }
    uart_printf("CONTROL 0x000 [%02X %02X]: %s\n", cmd, node, unidrive_send_control(cmd, node) ? "queued" : "REFUSED");
}

static void cmd_drvenc(int argc, char **argv)
{
    uint8_t node;
    if (argc < 2) { uart_puts("usage: drvenc <n 1-4>\n"); return; }
    if (!parse_node(argv[1], false, &node)) { return; }
    uart_printf("SPEED_CMD coast + reset encoder to node %u: %s\n", node,
                unidrive_send_speed(node, UD_MODE_COAST, 0, 0, UD_FLAG_RESET_ENC) ? "queued" : "REFUSED");
}

static void cmd_drvparam(int argc, char **argv)
{
    uint8_t node, op;
    uint16_t idx = 0;
    ud_param_t p = { 0 };
    if (argc < 3) { uart_puts("usage: drvparam <n> read <idx> | write <idx> <value> | save\n"); return; }
    if (!parse_node(argv[1], false, &node)) { return; }
    if (strcmp(argv[2], "read") == 0 && argc >= 4)       { op = UD_P_READ;  idx = (uint16_t)strtoul(argv[3], NULL, 0); }
    else if (strcmp(argv[2], "write") == 0 && argc >= 5) { op = UD_P_WRITE; idx = (uint16_t)strtoul(argv[3], NULL, 0);
                                                           p.value.f = strtof(argv[4], NULL); }
    else if (strcmp(argv[2], "save") == 0)               { op = UD_P_SAVE; }
    else { uart_puts("usage: drvparam <n> read <idx> | write <idx> <value> | save\n"); return; }

    if (!unidrive_send_param(node, op, idx, p.value.u)) { uart_puts("PARAM_REQ refused by CAN\n"); return; }
    for (int t = 0; t < 20; t++) {                           /* wait up to 200 ms */
        vTaskDelay(pdMS_TO_TICKS(10));
        if (unidrive_take_param(node, &p)) {
            char v[16];
            fmt_fixed(v, sizeof(v), p.value.f, 4);
            if (p.op == UD_P_ERROR) {
                uart_printf("node %u param %u: ERROR code 0x%08lX\n", node, p.index, (unsigned long)p.value.u);
            } else {
                uart_printf("node %u op 0x%02X param %u = %s (raw 0x%08lX)\n", node, p.op, p.index, v,
                            (unsigned long)p.value.u);
            }
            return;
        }
    }
    uart_puts("no PARAM_RESP within 200 ms\n");
}

static void cmd_spi(int argc, char **argv)
{
    uint8_t tx[SPI_BUS_MAX_XFER], rx[SPI_BUS_MAX_XFER];
    if (argc < 3) { uart_puts("usage: spi <cs 1-3> <hex bytes>\n"); return; }
    const int cs = atoi(argv[1]);
    if (cs < 1 || cs > 3) { uart_puts("cs must be 1, 2 or 3\n"); return; }
    size_t n = 0;
    for (int i = 2; i < argc && n < sizeof(tx); i++) {
        tx[n++] = (uint8_t)strtoul(argv[i], NULL, 16);
    }
    spi_status_t r = spi_bus_xfer((spi_dev_t)(cs - 1), tx, rx, n, pdMS_TO_TICKS(10));
    uart_printf("status %d, rx:", (int)r);
    for (size_t i = 0; i < n; i++) { uart_printf(" %02X", rx[i]); }
    uart_puts("\n");
}

static void cmd_cantx(int argc, char **argv)
{
    uint8_t d[8];
    if (argc < 2) { uart_puts("usage: cantx <id hex> [up to 8 hex bytes]\n"); return; }
    const uint16_t id = (uint16_t)strtoul(argv[1], NULL, 16);
    uint8_t dlc = 0;
    for (int i = 2; i < argc && dlc < 8u; i++) {
        d[dlc++] = (uint8_t)strtoul(argv[i], NULL, 16);
    }
    uart_printf("cantx 0x%03X dlc %u: %s\n", id, dlc, can_bus_send(id, d, dlc) ? "queued" : "REFUSED (ring full, bus-off or bad id)");
}

static void cmd_canburst(int argc, char **argv)
{
    const int n = (argc >= 2) ? atoi(argv[1]) : 5;
    int queued = 0;
    for (int i = 0; i < n; i++) {
        const uint8_t d[2] = { (uint8_t)i, (uint8_t)(i >> 8) };   /* frame number, little-endian */
        if (can_bus_send((uint16_t)(0x201 + (i % 4)), d, 2)) { queued++; }
    }
    uart_printf("canburst: %d of %d queued\n", queued, n);
}

/* Round-trip test against a node that echoes: sends to 0x200+n, expects the same DLC and bytes back on
 * 0x280+n (an ID the H562's filters accept). The F103 board does this in its echo mode.
 * Each frame is unique (sequence number, timestamp), so a stale or reordered echo is caught. */
static void hex8(char *out, const uint8_t *d, unsigned n)
{
    static const char digits[] = "0123456789ABCDEF";
    unsigned k = 0;
    for (unsigned i = 0; i < n; i++) {
        out[k++] = ' '; out[k++] = digits[d[i] >> 4]; out[k++] = digits[d[i] & 0x0Fu];
    }
    out[k] = '\0';
}

static void cmd_canping(int argc, char **argv)
{
    int count = (argc >= 2) ? atoi(argv[1]) : 10;
    int node  = (argc >= 3) ? atoi(argv[2]) : 1;
    if (count < 1) { count = 1; }
    if (count > 100000) { count = 100000; }
    if (node < 1 || node > 4) { uart_puts("usage: canping [count] [node 1-4]\n"); return; }
    const uint16_t tx_id = (uint16_t)(0x200 + node), rx_id = (uint16_t)(0x280 + node);
    const bool verbose = count <= 20;
    uint32_t ok = 0, lost = 0, wrong = 0, refused = 0, other = 0;
    uint32_t rtt_min = UINT32_MAX, rtt_max = 0;
    uint64_t rtt_sum = 0;
    char txs[25], rxs[25];

    uart_printf("canping: %d frames 0x%03X -> expect the same bytes back on 0x%03X, 50 ms timeout, any key stops\n",
                count, tx_id, rx_id);
    canrx_pause(true);                                   /* read the queue here instead of the canrx task */
    can_frame_t f;
    while (can_bus_receive(&f, 0)) { }                   /* start clean */

    for (int i = 0; i < count; i++) {
        const uint32_t t0 = time_us();
        uint8_t d[8] = { (uint8_t)i, (uint8_t)(i >> 8), (uint8_t)(i >> 16), (uint8_t)t0, (uint8_t)(t0 >> 8),
                         (uint8_t)(t0 >> 16), (uint8_t)~i, 0xEC };
        hex8(txs, d, 8);
        if (!can_bus_send(tx_id, d, 8)) {
            refused++;
            if (verbose) { uart_printf("  #%d TX 0x%03X%s  REFUSED (TX ring full or bus-off)\n", i, tx_id, txs); }
            vTaskDelay(pdMS_TO_TICKS(10));
            continue;
        }
        bool done = false;
        while (!done && time_since_us(t0) < 50000u) {
            if (!can_bus_receive(&f, pdMS_TO_TICKS(2))) { continue; }
            if (f.id != rx_id) { other++; continue; }    /* e.g. STATUS from an emulator still running */
            const uint32_t rtt = f.t_us - t0;
            hex8(rxs, f.data, f.dlc);
            if (f.dlc == 8u && memcmp(f.data, d, 8) == 0) {
                ok++;
                rtt_sum += rtt;
                if (rtt < rtt_min) { rtt_min = rtt; }
                if (rtt > rtt_max) { rtt_max = rtt; }
                if (verbose) { uart_printf("  #%d TX 0x%03X%s  RX 0x%03X%s  OK %lu us\n", i, tx_id, txs, f.id, rxs, (unsigned long)rtt); }
            } else {
                wrong++;
                uart_printf("  #%d TX 0x%03X%s  RX 0x%03X DLC %u%s  MISMATCH\n", i, tx_id, txs, f.id, f.dlc, rxs);
            }
            done = true;
        }
        if (!done) {
            lost++;
            if (verbose || lost <= 5u) { uart_printf("  #%d TX 0x%03X%s  no echo within 50 ms\n", i, tx_id, txs); }
        }
        if (key_pressed()) { uart_puts("stopped by key (that input line was discarded)\n"); count = i + 1; break; }
        if (!verbose) { vTaskDelay(1); }                 /* about 1000 round trips a second at most */
    }
    canrx_pause(false);

    can_status_t c;
    can_bus_get_status(&c);
    uart_printf("canping: %lu ok, %lu no echo, %lu mismatch, %lu refused, %lu other frames ignored -> %s\n",
                (unsigned long)ok, (unsigned long)lost, (unsigned long)wrong, (unsigned long)refused,
                (unsigned long)other, (ok == (uint32_t)count) ? "PASS" : "FAIL");
    if (ok) {
        uart_printf("  round trip min %lu avg %lu max %lu us\n", (unsigned long)rtt_min,
                    (unsigned long)(rtt_sum / ok), (unsigned long)rtt_max);
    }
    uart_printf("  TEC %u REC %u%s%s, last error %u\n", c.tec, c.rec, c.bus_off ? " BUS-OFF" : "",
                c.error_passive ? " error-passive" : "", c.last_error);
}

static void cmd_faults(void)
{
    const uint32_t m = status_led_active();
    uart_puts("LED_3 (D4) blink codes: long flashes = subsystem, short flashes = problem\n");
    for (unsigned f = 0; f < SL_COUNT; f++) {
        uint8_t l, s; const char *t;
        status_led_describe((sl_fault_t)f, &l, &s, &t);
        uart_printf("  %s %u-%u  %s\n", (m & (1u << f)) ? "ACTIVE" : "      ", l, s, t);
    }
    if (m == 0u) { uart_puts("No active fault, LED_3 is off.\n"); }
}

static void cmd_canmode(int argc, char **argv)
{
    can_mode_t m;
    if (argc < 2)                          { uart_puts("usage: canmode normal|silent|loop\n"); return; }
    if (strcmp(argv[1], "normal") == 0)    { m = CAN_MODE_NORMAL; }
    else if (strcmp(argv[1], "silent") == 0) { m = CAN_MODE_SILENT; }
    else if (strcmp(argv[1], "loop") == 0) { m = CAN_MODE_LOOPBACK; }
    else                                   { uart_puts("unknown mode\n"); return; }
    uart_printf("CAN mode %s: %s\n", argv[1], can_bus_start(m) ? "ok" : "FAILED");
}

static void cmd_crc(const char *text)
{
    const size_t n = strlen(text);
    uart_printf("\"%s\": CRC16 hw 0x%04X sw 0x%04X, CRC8 0x%02X\n", text,
                crc16_ccitt(text, n), crc16_ccitt_sw(text, n), crc8_j1850(text, n));
}

/* Simulated firmware hang: interrupts masked, every task stopped, nobody kicks the IWDG. */
static void cmd_wdtstall(void)
{
#if CFG_IWDG_ENABLE
    uart_printf("Hanging now. Expect a reset within %u ms with 'reset cause: IWDG'.\n", (unsigned)CFG_IWDG_TIMEOUT_MS);
    uart_flush(pdMS_TO_TICKS(100));
    taskDISABLE_INTERRUPTS();
    for (;;) { }
#else
    uart_puts("IWDG is off (CFG_IWDG_ENABLE 0), this would hang forever. Refused.\n");
#endif
}

static void execute(char *line)
{
    char *argv[ARGS_MAX];
    int argc = 0;
    char *rest = line;
    while (*rest == ' ') { rest++; }
    const char *crc_text = (strncmp(rest, "crc ", 4) == 0) ? rest + 4 : NULL;

    for (char *tok = strtok(line, " "); tok && argc < (int)ARGS_MAX; tok = strtok(NULL, " ")) {
        argv[argc++] = tok;
    }
    if (argc == 0) { return; }

    if (link_console_execute(argc, argv)) { return; }

    /* L3 bring-up commands talk to the drivers (or the CAN controller) directly. The L5 control task must
     * not send at the same time, so they only run while not ARMED, with the control task's CAN output off. */
    static const char *const raw[] = { "drvspeed", "drvduty", "drvctl", "drvenc", "drvparam", "cantx",
                                       "canburst", "canping", "canmode", "selftest" };
    bool bypassed = false;
    for (unsigned k = 0; k < sizeof(raw) / sizeof(raw[0]); k++) {
        if (strcmp(argv[0], raw[k]) == 0) {
            if (!control_bypass(true)) { uart_puts("refused while ARMED (or still stopping): disarm first\n"); return; }
            bypassed = true;
            break;
        }
    }
    if      (strcmp(argv[0], "help") == 0)       { cmd_help(); }
    else if (strcmp(argv[0], "stat") == 0)       { cmd_stat(); }
    else if (strcmp(argv[0], "top") == 0)        { cmd_top(); }
    else if (strcmp(argv[0], "imu") == 0)        { cmd_imu(argc, argv); }
    else if (strcmp(argv[0], "imustream") == 0)  { cmd_imustream(argc, argv); }
    else if (strcmp(argv[0], "drv") == 0)        { cmd_drv(argc, argv); }
    else if (strcmp(argv[0], "drvspeed") == 0)   { cmd_drvspeed(argc, argv, UD_MODE_SPEED); }
    else if (strcmp(argv[0], "drvduty") == 0)    { cmd_drvspeed(argc, argv, UD_MODE_DUTY); }
    else if (strcmp(argv[0], "drvctl") == 0)     { cmd_drvctl(argc, argv); }
    else if (strcmp(argv[0], "drvenc") == 0)     { cmd_drvenc(argc, argv); }
    else if (strcmp(argv[0], "drvparam") == 0)   { cmd_drvparam(argc, argv); }
    else if (strcmp(argv[0], "spi") == 0)        { cmd_spi(argc, argv); }
    else if (strcmp(argv[0], "cantx") == 0)      { cmd_cantx(argc, argv); }
    else if (strcmp(argv[0], "canburst") == 0)   { cmd_canburst(argc, argv); }
    else if (strcmp(argv[0], "canping") == 0)    { cmd_canping(argc, argv); }
    else if (strcmp(argv[0], "canmon") == 0)     { canrx_set_monitor(!canrx_monitor());
                                                   uart_printf("CAN monitor %s\n", canrx_monitor() ? "on" : "off"); }
    else if (strcmp(argv[0], "canmode") == 0)    { cmd_canmode(argc, argv); }
    else if (strcmp(argv[0], "canrecover") == 0) { can_bus_recover(); uart_puts("recovery requested\n"); }
    else if (strcmp(argv[0], "crc") == 0)        { cmd_crc(crc_text ? crc_text : ""); }
    else if (strcmp(argv[0], "selftest") == 0)   { canrx_pause(true);          /* it reads its own loopback frames */
                                                   status_led_set_selftest(selftest_run());
                                                   canrx_pause(false); }
    else if (strcmp(argv[0], "faults") == 0)     { cmd_faults(); }
    else if (strcmp(argv[0], "wdtstall") == 0)   { cmd_wdtstall(); }
    else if (strcmp(argv[0], "reboot") == 0)     { uart_flush(pdMS_TO_TICKS(50)); NVIC_SystemReset(); }
    else                                         { uart_printf("unknown command '%s', try help\n", argv[0]); }
    if (bypassed) { control_bypass(false); }
}

void bringup_shell_run(void)
{
    char   line[LINE_MAX + 1];
    size_t len = 0;
    char   in[32];

    uart_puts("\n");
    link_console_boot_notice();
    uart_puts("Type 'help' for commands.\n> ");
    for (;;) {
        const size_t n = uart_read(in, sizeof(in), pdMS_TO_TICKS(10));
        for (size_t i = 0; i < n; i++) {
            const char c = in[i];
            if (c == '\r' || c == '\n') {
                if (c == '\n' && len == 0u) { continue; }   /* second half of \r\n */
                uart_puts("\n");
                line[len] = '\0';
                execute(line);
                len = 0;
                uart_puts("> ");
            } else if (c == '\b' || c == 0x7F) {
                if (len) { len--; uart_write("\b \b", 3, pdMS_TO_TICKS(100)); }
            } else if (c >= ' ' && len < LINE_MAX) {
                line[len++] = c;
                uart_write(&c, 1, pdMS_TO_TICKS(100));      /* echo; never block the shell for good */
            }
        }
        stream_poll();                                       /* CAN frames now go to the canrx task */
        link_console_poll();
    }
}

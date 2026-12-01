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

static bool monitor;

void link_console_help(void)
{
    uart_puts("  link [clear|raw|pins]     SPI link to the Pi: counters, turnaround, DRDY; raw = last frames in hex;\n"
              "                            pins = count edges on NSS/SCK/MOSI/MISO for 1 s (run Pi 'poll -r 0')\n"
              "  linkmon                   toggle printing every SPI frame (type, seq, ack)\n"
              "  status                    what the next TELEMETRY frame reports (state, faults, wheels, IMU)\n"
              "  param [list]              all parameters with range, default and unit\n"
              "  param get <id|name>\n"
              "  param set <id|name> <value>   RAM only until 'param save'\n"
              "  param save | defaults     write to flash | load defaults into RAM\n");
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

void link_console_poll(void)
{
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
static const char *const fault_names[32] = {
    [3] = "IMU_FAIL", [4] = "DRV1_OFFLINE", [5] = "DRV2_OFFLINE", [6] = "DRV3_OFFLINE", [7] = "DRV4_OFFLINE",
    [8] = "DRV1_FAULT", [9] = "DRV2_FAULT", [10] = "DRV3_FAULT", [11] = "DRV4_FAULT",
    [12] = "CAN_BUS_OFF", [13] = "CAN_ERR_PASSIVE", [18] = "WDT_RESET", [19] = "PARAM_INVALID",
};

static void cmd_status(void)
{
    static const char *const states[] = { "BOOT", "DISARMED", "ARMED", "ESTOP", "FAULT" };
    sp_telemetry_t t;
    link_app_snapshot(&t);
    uart_printf("state %s, drivers online 0x%X, faults 0x%08lX", t.state < 5 ? states[t.state] : "?",
                t.drv_online, (unsigned long)t.faults);
    for (unsigned b = 0; b < 32u; b++) {
        if (t.faults & (1u << b)) { uart_printf(" %s", fault_names[b] ? fault_names[b] : "?"); }
    }
    uart_puts("\n");
    for (unsigned n = 0; n < 4u; n++) {
        char spd[16];
        fmt_f(spd, sizeof(spd), (float)t.wheel_spd[n] / 10.0f);
        uart_printf("  wheel %u: %s rpm, pos %ld, |I| %u.%u A\n", n + 1u, spd, (long)t.wheel_pos[n],
                    t.motor_i[n] / 10u, t.motor_i[n] % 10u);
    }
    char vb[16], tc[16];
    fmt_f(vb, sizeof(vb), (float)t.vbus / 100.0f);
    fmt_f(tc, sizeof(tc), (float)t.imu_temp / 100.0f);
    uart_printf("  vbus %s V, imu acc %d %d %d gyr %d %d %d (raw), temp %s C\n", vb,
                t.acc[0], t.acc[1], t.acc[2], t.gyr[0], t.gyr[1], t.gyr[2], tc);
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
        const prm_status_t s = link_app.is_armed() ? PRM_ARMED : param_set((uint16_t)i, v);
        uart_printf("set: %s\n", st[s]);
        print_param(i);
    } else if (strcmp(sub, "save") == 0) {
        if (link_app.is_armed()) { uart_puts("refused while armed\n"); return; }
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

bool link_console_execute(int argc, char **argv)
{
    if      (strcmp(argv[0], "link") == 0)    { cmd_link(argc, argv); }
    else if (strcmp(argv[0], "linkmon") == 0) { monitor = !monitor;
                                                uart_printf("link monitor %s\n", monitor ? "on" : "off"); }
    else if (strcmp(argv[0], "status") == 0)  { cmd_status(); }
    else if (strcmp(argv[0], "param") == 0)   { cmd_param(argc, argv); }
    else { return false; }
    return true;
}

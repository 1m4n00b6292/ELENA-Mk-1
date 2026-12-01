/**
 * @file    can_tester.c
 * @brief   See can_tester.h. Bare-metal, HAL only, no RTOS. The UNIDRIVE emulator (L3) is in unidrive_emu.c.
 *
 * Board (VolRemote Prototype 2):
 *   CAN    PA11 RX / PA12 TX -> TJA1051T (S tied to GND = normal mode), 120 R termination on board
 *   UART   USART2 PA2 TX / PA3 RX (header J7 pins 3 and 4). USART1 pins drive relays, do not use them.
 *   LEDs   PB10..PB15 active high (D1..D6)
 *   Relays PA8, PA10, PA9, PA15 are ACTIVE LOW. This file never touches them: leave them unassigned
 *          in CubeMX so they stay high-Z after reset and all four relays stay off.
 */
#include "can_tester.h"
#include <stdarg.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "main.h"
#include "unidrive_emu.h"

extern CAN_HandleTypeDef  hcan;
extern UART_HandleTypeDef huart2;

/* ------------------------------------------------------------------ LEDs */
#define LED_PORT        GPIOB
#define LED_HEARTBEAT   GPIO_PIN_10   /* D1: 1 Hz blink = firmware alive        */
#define LED_RX          GPIO_PIN_11   /* D2: flashes on every received frame    */
#define LED_TX          GPIO_PIN_12   /* D3: flashes on every transmitted frame */
#define LED_ERR         GPIO_PIN_13   /* D4: on while error-passive or bus-off  */
#define LED_BUSOFF      GPIO_PIN_14   /* D5: on while bus-off                   */
#define LED_FLOOD       GPIO_PIN_15   /* D6: on while a flood is running        */
#define FLASH_MS        30u

/* ------------------------------------------------------------------ RX ring (filled in the CAN ISR) */
typedef struct {
    uint32_t t_ms;
    uint32_t id;
    uint8_t  ext, rtr, dlc;
    uint8_t  data[8];
} frame_t;

#define RX_RING_LEN  128u
static frame_t           rx_ring[RX_RING_LEN];
static volatile uint32_t rx_head, rx_tail, rx_overflow;

/* ------------------------------------------------------------------ UART RX ring (filled in the UART ISR) */
#define UART_RING_LEN 128u
static uint8_t           uart_ring[UART_RING_LEN];
static volatile uint32_t uart_head, uart_tail;
static uint8_t           uart_byte;

/* ------------------------------------------------------------------ state */
static bool     monitor = true;
static uint32_t rx_total, tx_total, tx_fail;
static uint32_t led_rx_until, led_tx_until;

/* Flood generator, run from tester_poll() so the monitor keeps working. */
static struct {
    bool     active;
    uint32_t id, count, sent, failed, period_ms, next_ms;
    bool     ext;
} flood;

/* Checker for the H562 `canburst` command: IDs 0x201..0x204, data[0..1] = frame number (LE). */
static struct {
    uint32_t frames, gaps, last_n, last_ms;
    bool     have_last;
} burst;

/* ------------------------------------------------------------------ output */
static void tprintf(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
static void tprintf(const char *fmt, ...)
{
    char buf[200];
    char out[sizeof(buf) * 2];
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    if (n <= 0) { return; }
    if (n >= (int)sizeof(buf)) { n = (int)sizeof(buf) - 1; }
    size_t m = 0;
    for (int i = 0; i < n; i++) {          /* "\n" -> "\r\n" */
        if (buf[i] == '\n') { out[m++] = '\r'; }
        out[m++] = buf[i];
    }
    HAL_UART_Transmit(&huart2, (uint8_t *)out, (uint16_t)m, 100);
}

/* ------------------------------------------------------------------ CAN */
static bool can_tx(uint32_t id, bool ext, bool rtr, const uint8_t *data, uint8_t dlc)
{
    CAN_TxHeaderTypeDef h = {
        .StdId = ext ? 0 : id,
        .ExtId = ext ? id : 0,
        .IDE   = ext ? CAN_ID_EXT : CAN_ID_STD,
        .RTR   = rtr ? CAN_RTR_REMOTE : CAN_RTR_DATA,
        .DLC   = dlc,
        .TransmitGlobalTime = DISABLE,
    };
    uint8_t  zero[8] = { 0 };
    uint32_t mailbox;
    const uint32_t start = HAL_GetTick();

    /* 3 mailboxes; wait up to 20 ms for one to free up (bus busy or no ACK). */
    while (HAL_CAN_GetTxMailboxesFreeLevel(&hcan) == 0u) {
        if (HAL_GetTick() - start > 20u) { tx_fail++; return false; }
    }
    if (HAL_CAN_AddTxMessage(&hcan, &h, data ? (uint8_t *)data : zero, &mailbox) != HAL_OK) {
        tx_fail++;
        return false;
    }
    tx_total++;
    HAL_GPIO_WritePin(LED_PORT, LED_TX, GPIO_PIN_SET);
    led_tx_until = HAL_GetTick() + FLASH_MS;
    return true;
}

/* Used by unidrive_emu.c */
bool tester_can_send(uint16_t id, const uint8_t *data, uint8_t dlc) { return can_tx(id, false, false, data, dlc); }

void tester_printf(const char *fmt, ...)
{
    char buf[160];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    tprintf("%s", buf);
}

void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hc)
{
    CAN_RxHeaderTypeDef h;
    uint8_t d[8];
    while (HAL_CAN_GetRxFifoFillLevel(hc, CAN_RX_FIFO0) > 0u) {
        if (HAL_CAN_GetRxMessage(hc, CAN_RX_FIFO0, &h, d) != HAL_OK) { break; }
        const uint32_t next = (rx_head + 1u) % RX_RING_LEN;
        if (next == rx_tail) { rx_overflow++; continue; }
        frame_t *f = &rx_ring[rx_head];
        f->t_ms = HAL_GetTick();
        f->ext  = (h.IDE == CAN_ID_EXT);
        f->rtr  = (h.RTR == CAN_RTR_REMOTE);
        f->id   = f->ext ? h.ExtId : h.StdId;
        f->dlc  = (uint8_t)(h.DLC > 8u ? 8u : h.DLC);
        memcpy(f->data, d, 8);
        rx_head = next;
    }
}

static void print_frame(const frame_t *f)
{
    tprintf("%8lu ms  RX %s 0x%0*lX %s DLC %u :", (unsigned long)f->t_ms, f->ext ? "ext" : "std",
            f->ext ? 8 : 3, (unsigned long)f->id, f->rtr ? "RTR" : "   ", f->dlc);
    if (!f->rtr) {
        for (unsigned i = 0; i < f->dlc; i++) { tprintf(" %02X", f->data[i]); }
    }
    tprintf("\n");
}

static void check_burst(const frame_t *f)
{
    if (f->ext || f->rtr || f->id < 0x201u || f->id > 0x204u || f->dlc != 2u) { return; }
    const uint32_t n = (uint32_t)f->data[0] | ((uint32_t)f->data[1] << 8);
    /* A new burst starts at 0, or after 1 s of silence. */
    if (n == 0u || !burst.have_last || (f->t_ms - burst.last_ms) > 1000u) {
        burst.frames = 0; burst.gaps = 0; burst.have_last = false;
    }
    if (burst.have_last && n != burst.last_n + 1u) { burst.gaps++; }
    if (f->id != 0x201u + (n % 4u)) { burst.gaps++; }       /* wrong ID for this frame number */
    burst.frames++;
    burst.last_n = n;
    burst.last_ms = f->t_ms;
    burst.have_last = true;
}

static void drain_rx(void)
{
    while (rx_tail != rx_head) {
        const frame_t f = rx_ring[rx_tail];
        rx_tail = (rx_tail + 1u) % RX_RING_LEN;
        rx_total++;
        HAL_GPIO_WritePin(LED_PORT, LED_RX, GPIO_PIN_SET);
        led_rx_until = HAL_GetTick() + FLASH_MS;
        check_burst(&f);
        /* Frames the emulator answered are not printed: at 100 Hz they would swamp the UART. */
        const bool used = !f.ext && !f.rtr && emu_on_frame(f.id, f.data, f.dlc);
        if (monitor && !flood.active && !used) { print_frame(&f); }   /* keep the UART free during a flood */
    }
}

/* ------------------------------------------------------------------ UART input */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *hu)
{
    if (hu->Instance != USART2) { return; }
    const uint32_t next = (uart_head + 1u) % UART_RING_LEN;
    if (next != uart_tail) { uart_ring[uart_head] = uart_byte; uart_head = next; }
    HAL_UART_Receive_IT(&huart2, &uart_byte, 1);
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *hu)
{
    if (hu->Instance != USART2) { return; }
    HAL_UART_Receive_IT(&huart2, &uart_byte, 1);       /* overrun/framing: just restart */
}

/* ------------------------------------------------------------------ commands */
static uint8_t parse_bytes(int argc, char **argv, int first, uint8_t *d)
{
    uint8_t n = 0;
    for (int i = first; i < argc && n < 8u; i++) { d[n++] = (uint8_t)strtoul(argv[i], NULL, 16); }
    return n;
}

static void cmd_help(void)
{
    tprintf("ELENA CAN tester (F103, 250 kbit/s). All numbers are hex except counts and ms.\n"
            "  send <id> [b0..b7]      standard data frame, e.g. send 281 11 22 33\n"
            "  sendx <id> [b0..b7]     extended (29-bit) data frame, e.g. sendx 18FF0001 01\n"
            "  rtr <id> [dlc]          standard remote frame\n"
            "  flood <id> <n> [ms]     send n frames to <id>, one every ms (default 1), data = counter\n"
            "  stop                    stop a running flood\n"
            "  suite                   L2-6 filter test: 5 frames the H562 must accept, 7 it must reject\n"
            "  burst                   result of the last H562 'canburst' (IDs 201..204)\n"
            "  mon on|off              print received frames (default on)\n"
            "  stat                    counters, TEC/REC, error state\n"
            "  emu                     UNIDRIVE emulator table (L3 tests)\n"
            "  emu <n 0-4> on|off      emulate driver n (0 = all four): BOOT, FEEDBACK, STATUS, CONTROL, PARAM\n"
            "  emu <n> fault <hex>     raise driver faults (STATUS bits), sends FAULT_EVENT\n"
            "  emu <n> badcrc [k]      next k FEEDBACK frames go out with a wrong CRC-8\n"
            "  emu <n> mute <ms>       driver n stops sending for ms (offline test)\n"
            "  emu <n> boot            send the BOOT frame again (driver reboot)\n"
            "  emu timeout on|off      100 ms SPEED_CMD timeout fault (default on, like a real driver)\n"
            "  clear                   reset counters\n");
}

static void cmd_stat(void)
{
    const uint32_t esr = hcan.Instance->ESR;
    static const char *lec_str[8] = { "none", "stuff", "form", "ACK", "bit1", "bit0", "CRC", "-" };
    tprintf("rx %lu (ring overflow %lu) | tx %lu, failed %lu\n", (unsigned long)rx_total,
            (unsigned long)rx_overflow, (unsigned long)tx_total, (unsigned long)tx_fail);
    tprintf("TEC %lu REC %lu, last error %s%s%s%s\n",
            (unsigned long)((esr & CAN_ESR_TEC) >> CAN_ESR_TEC_Pos),
            (unsigned long)((esr & CAN_ESR_REC) >> CAN_ESR_REC_Pos),
            lec_str[(esr & CAN_ESR_LEC) >> CAN_ESR_LEC_Pos],
            (esr & CAN_ESR_BOFF) ? ", BUS-OFF" : "", (esr & CAN_ESR_EPVF) ? ", error-passive" : "",
            (esr & CAN_ESR_EWGF) ? ", warning" : "");
}

static void cmd_suite(void)
{
    static const struct { uint32_t id; bool ext, rtr, accept; const char *what; } t[] = {
        { 0x081,      false, false, true,  "FAULT_EVENT driver 1   -> FIFO0" },
        { 0x284,      false, false, true,  "FEEDBACK driver 4      -> FIFO0" },
        { 0x301,      false, false, true,  "STATUS driver 1        -> FIFO1" },
        { 0x584,      false, false, true,  "PARAM_RESP driver 4    -> FIFO1" },
        { 0x701,      false, false, true,  "BOOT driver 1          -> FIFO1" },
        { 0x080,      false, false, false, "just below FAULT range" },
        { 0x085,      false, false, false, "just above FAULT range" },
        { 0x202,      false, false, false, "SPEED_CMD (H562 sends it, never receives)" },
        { 0x600,      false, false, false, "PARAM_REQ base" },
        { 0x123,      false, false, false, "unknown ID" },
        { 0x18FF0001, true,  false, false, "extended ID" },
        { 0x281,      false, true,  false, "remote frame on an accepted ID" },
    };
    uint8_t d[8];
    tprintf("Sending %u frames, 20 ms apart. On the H562 run 'canmon' first.\n", (unsigned)(sizeof(t) / sizeof(t[0])));
    for (unsigned i = 0; i < sizeof(t) / sizeof(t[0]); i++) {
        for (unsigned k = 0; k < 8u; k++) { d[k] = (uint8_t)(0xA0u + i); }   /* A0.., A1.., marks the step */
        const bool ok = can_tx(t[i].id, t[i].ext, t[i].rtr, d, 8);
        tprintf("  %-6s 0x%0*lX  %-44s %s\n", t[i].accept ? "ACCEPT" : "REJECT", t[i].ext ? 8 : 3,
                (unsigned long)t[i].id, t[i].what, ok ? "" : "(TX FAILED)");
        HAL_Delay(20);
        drain_rx();
    }
    tprintf("Expect exactly 5 frames on the H562 (data A0..A4), none of the REJECT ones.\n");
}

static void cmd_burst(void)
{
    if (burst.frames == 0u) { tprintf("no canburst frames seen yet (run 'canburst 20' on the H562)\n"); return; }
    tprintf("last canburst: %lu frames, last frame number %lu, %lu gaps/out-of-order -> %s\n",
            (unsigned long)burst.frames, (unsigned long)burst.last_n, (unsigned long)burst.gaps,
            burst.gaps ? "FAIL" : "PASS");
}

static void execute(char *line)
{
    char *argv[12];
    int argc = 0;
    for (char *tok = strtok(line, " "); tok && argc < 12; tok = strtok(NULL, " ")) { argv[argc++] = tok; }
    if (argc == 0) { return; }
    uint8_t d[8];

    if (strcmp(argv[0], "help") == 0) {
        cmd_help();
    } else if ((strcmp(argv[0], "send") == 0 || strcmp(argv[0], "sendx") == 0) && argc >= 2) {
        const bool ext = argv[0][4] == 'x';
        const uint32_t id = strtoul(argv[1], NULL, 16) & (ext ? 0x1FFFFFFFu : 0x7FFu);
        const uint8_t n = parse_bytes(argc, argv, 2, d);
        tprintf("TX %s 0x%lX DLC %u %s\n", ext ? "ext" : "std", (unsigned long)id, n,
                can_tx(id, ext, false, d, n) ? "ok" : "FAILED (no free mailbox: no ACK or bus-off?)");
    } else if (strcmp(argv[0], "rtr") == 0 && argc >= 2) {
        const uint32_t id = strtoul(argv[1], NULL, 16) & 0x7FFu;
        const uint8_t dlc = (uint8_t)((argc >= 3) ? (atoi(argv[2]) & 0xF) : 8);
        tprintf("TX RTR 0x%03lX DLC %u %s\n", (unsigned long)id, dlc > 8 ? 8 : dlc,
                can_tx(id, false, true, NULL, dlc > 8 ? 8 : dlc) ? "ok" : "FAILED");
    } else if (strcmp(argv[0], "flood") == 0 && argc >= 3) {
        flood.id        = strtoul(argv[1], NULL, 16);
        flood.ext       = flood.id > 0x7FFu;
        flood.count     = strtoul(argv[2], NULL, 10);
        flood.period_ms = (argc >= 4) ? strtoul(argv[3], NULL, 10) : 1u;
        flood.sent = flood.failed = 0;
        flood.next_ms = HAL_GetTick();
        flood.active = flood.count > 0u;
        HAL_GPIO_WritePin(LED_PORT, LED_FLOOD, flood.active ? GPIO_PIN_SET : GPIO_PIN_RESET);
        tprintf("flood 0x%lX: %lu frames every %lu ms (monitor output paused)\n", (unsigned long)flood.id,
                (unsigned long)flood.count, (unsigned long)flood.period_ms);
    } else if (strcmp(argv[0], "stop") == 0) {
        flood.count = flood.sent;
    } else if (strcmp(argv[0], "suite") == 0) {
        if (emu_any_active()) { tprintf("turn the emulator off first (emu 0 off)\n"); return; }
        cmd_suite();
    } else if (strcmp(argv[0], "burst") == 0) {
        cmd_burst();
    } else if (strcmp(argv[0], "mon") == 0 && argc >= 2) {
        monitor = strcmp(argv[1], "on") == 0;
        tprintf("monitor %s\n", monitor ? "on" : "off");
    } else if (strcmp(argv[0], "emu") == 0) {
        emu_command(argc, argv);
    } else if (strcmp(argv[0], "stat") == 0) {
        cmd_stat();
    } else if (strcmp(argv[0], "clear") == 0) {
        rx_total = tx_total = tx_fail = rx_overflow = 0;
        memset(&burst, 0, sizeof(burst));
        tprintf("counters cleared\n");
    } else {
        tprintf("unknown or incomplete command '%s', try help\n", argv[0]);
    }
}

static void poll_uart(void)
{
    static char   line[96];
    static size_t len;
    while (uart_tail != uart_head) {
        const char c = (char)uart_ring[uart_tail];
        uart_tail = (uart_tail + 1u) % UART_RING_LEN;
        if (c == '\r' || c == '\n') {
            if (len == 0u) { continue; }
            tprintf("\n");
            line[len] = '\0';
            execute(line);
            len = 0;
            tprintf("> ");
        } else if ((c == '\b' || c == 0x7F) && len) {
            len--;
            tprintf("\b \b");
        } else if (c >= ' ' && len < sizeof(line) - 1u) {
            line[len++] = c;
            HAL_UART_Transmit(&huart2, (uint8_t *)&c, 1, 10);   /* echo */
        }
    }
}

static void run_flood(void)
{
    if (!flood.active) { return; }
    const uint32_t now = HAL_GetTick();
    if ((int32_t)(now - flood.next_ms) < 0) { return; }
    flood.next_ms += flood.period_ms;
    uint8_t d[8] = { 0 };
    memcpy(d, &flood.sent, 4);                                  /* counter, little-endian */
    if (!can_tx(flood.id, flood.ext, false, d, 8)) { flood.failed++; }
    flood.sent++;
    if (flood.sent >= flood.count) {
        flood.active = false;
        HAL_GPIO_WritePin(LED_PORT, LED_FLOOD, GPIO_PIN_RESET);
        tprintf("flood done: %lu sent, %lu failed\n> ", (unsigned long)(flood.sent - flood.failed),
                (unsigned long)flood.failed);
    }
}

static void update_leds(void)
{
    static uint32_t hb_ms;
    const uint32_t now = HAL_GetTick();
    const uint32_t esr = hcan.Instance->ESR;
    if (now - hb_ms >= 500u) { hb_ms = now; HAL_GPIO_TogglePin(LED_PORT, LED_HEARTBEAT); }
    if ((int32_t)(now - led_rx_until) >= 0) { HAL_GPIO_WritePin(LED_PORT, LED_RX, GPIO_PIN_RESET); }
    if ((int32_t)(now - led_tx_until) >= 0) { HAL_GPIO_WritePin(LED_PORT, LED_TX, GPIO_PIN_RESET); }
    HAL_GPIO_WritePin(LED_PORT, LED_ERR, (esr & (CAN_ESR_EPVF | CAN_ESR_BOFF)) ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(LED_PORT, LED_BUSOFF, (esr & CAN_ESR_BOFF) ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

/* ------------------------------------------------------------------ entry points */
void tester_init(void)
{
    /* Accept everything (standard and extended, data and remote) into FIFO0: one 32-bit mask filter, mask 0. */
    CAN_FilterTypeDef f = {
        .FilterIdHigh = 0, .FilterIdLow = 0, .FilterMaskIdHigh = 0, .FilterMaskIdLow = 0,
        .FilterFIFOAssignment = CAN_FILTER_FIFO0,
        .FilterBank = 0,
        .FilterMode = CAN_FILTERMODE_IDMASK,
        .FilterScale = CAN_FILTERSCALE_32BIT,
        .FilterActivation = ENABLE,
        .SlaveStartFilterBank = 14,
    };
    if (HAL_CAN_ConfigFilter(&hcan, &f) != HAL_OK ||
        HAL_CAN_ActivateNotification(&hcan, CAN_IT_RX_FIFO0_MSG_PENDING) != HAL_OK ||
        HAL_CAN_Start(&hcan) != HAL_OK) {
        tprintf("\nCAN start FAILED\n");
    }
    HAL_UART_Receive_IT(&huart2, &uart_byte, 1);

    /* LED self-check */
    const uint16_t all = LED_HEARTBEAT | LED_RX | LED_TX | LED_ERR | LED_BUSOFF | LED_FLOOD;
    HAL_GPIO_WritePin(LED_PORT, all, GPIO_PIN_SET);
    HAL_Delay(300);
    HAL_GPIO_WritePin(LED_PORT, all, GPIO_PIN_RESET);

    tprintf("\nELENA CAN tester on F103, 250 kbit/s, SYSCLK %lu MHz, CAN clock (APB1) %lu MHz\n",
            (unsigned long)(HAL_RCC_GetSysClockFreq() / 1000000u), (unsigned long)(HAL_RCC_GetPCLK1Freq() / 1000000u));
    tprintf("Type 'help'.\n> ");
}

void tester_poll(void)
{
    drain_rx();
    poll_uart();
    run_flood();
    emu_poll();
    update_leds();
}

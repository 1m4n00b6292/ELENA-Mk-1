/**
 * @file    status_led.c
 * @brief   Fault blink codes on LED_3, see status_led.h.
 */
#include "status_led.h"
#include "bsp.h"
#include "bsp_time.h"
#include "can_bus.h"
#include "imu_task.h"
#include "params.h"
#include "selftest.h"
#include "unidrive.h"
#include "uart_dma.h"

#define LONG_MS      900u
#define SHORT_MS     250u
#define GAP_MS       400u
#define REST_MS      3000u
#define GRACE_MS     3000u      /* after boot, give the IMU and the drivers time to come up */

static const struct { uint8_t longs, shorts; const char *text; } codes[SL_COUNT] = {
    [SL_DRV_OFFLINE] = { 1, 1, "motor driver offline (expected node silent for 300 ms)" },
    [SL_DRV_FAULT]   = { 1, 2, "motor driver reports FAULT or E-STOP" },
    [SL_CAN_BUSOFF]  = { 2, 1, "CAN bus-off" },
    [SL_CAN_PASSIVE] = { 2, 2, "CAN error-passive: frames not ACKed (no other node, cable, termination)" },
    [SL_IMU_DEAD]    = { 3, 1, "IMU not answering (unplugged, loose wire, no fresh data)" },
    [SL_SELFTEST]    = { 4, 1, "boot self-test failed (CRC, UART or CAN controller)" },
    [SL_UART_RX]     = { 5, 1, "console UART receiver not running (USART RX or its DMA stopped)" },
};

static volatile uint32_t selftest_fails;
static volatile uint32_t active;

/* Pattern player */
static int      cur = -1;          /* code being shown, -1 = none */
static uint8_t  pulse;             /* index of the current flash */
static bool     led_on;
static uint32_t left_ms;           /* time left in the current on/off phase */
static bool     resting;

void status_led_set_selftest(uint32_t fails)
{
    selftest_fails = fails & ~(uint32_t)ST_IMU_WHOAMI;
}

uint32_t status_led_active(void) { return active; }

void status_led_describe(sl_fault_t f, uint8_t *longs, uint8_t *shorts, const char **text)
{
    *longs = codes[f].longs;
    *shorts = codes[f].shorts;
    *text = codes[f].text;
}

static uint32_t check_faults(void)
{
    uint32_t m = 0;
    const bool booted = time_ms() > GRACE_MS;

    can_status_t c;
    can_bus_get_status(&c);
    if (c.bus_off)            { m |= 1u << SL_CAN_BUSOFF; }
    else if (c.error_passive) { m |= 1u << SL_CAN_PASSIVE; }

    if (booted) {
        const unsigned fitted = (unsigned)param_get(P_DRV_FITTED);
        for (uint8_t n = 1; n <= UD_NODES; n++) {
            if ((fitted & (1u << (n - 1u))) == 0u) { continue; }
            ud_node_t d;
            unidrive_get(n, &d);
            if (!d.online) {
                m |= 1u << SL_DRV_OFFLINE;
            } else if (d.have_status && (d.status.state == UD_ST_FAULT || d.status.state == UD_ST_ESTOP)) {
                m |= 1u << SL_DRV_FAULT;
            }
        }
        icm_sample_t s;
        if (!imu_latest(&s)) { m |= 1u << SL_IMU_DEAD; }
    }
    if (selftest_fails) { m |= 1u << SL_SELFTEST; }

    static uint32_t rx_bad_since;
    if (uart_rx_receiver_ok()) {
        rx_bad_since = 0;
    } else {
        if (rx_bad_since == 0u) { rx_bad_since = time_ms() | 1u; }
        if (time_ms() - rx_bad_since > 200u) { m |= 1u << SL_UART_RX; }
    }
    return m;
}

/* Length of flash number p of code c (longs first, then shorts), 0 when the code is done. */
static uint32_t flash_ms(int c, uint8_t p)
{
    if (p < codes[c].longs) { return LONG_MS; }
    if (p < codes[c].longs + codes[c].shorts) { return SHORT_MS; }
    return 0;
}

static void start_next(void)
{
    for (int k = 1; k <= (int)SL_COUNT; k++) {          /* round robin from the code after the last one */
        const int c = (cur + k + (int)SL_COUNT) % (int)SL_COUNT;
        if (active & (1u << c)) {
            cur = c;
            pulse = 0;
            led_on = true;
            resting = false;
            left_ms = flash_ms(c, 0);
            led_set(LED_FAULT, true);
            return;
        }
    }
}

void status_led_tick(uint32_t ms)
{
    active = check_faults();

    if (active == 0u) {                                 /* all clear: dark at once */
        if (cur >= 0 || led_on) { led_set(LED_FAULT, false); }
        cur = -1; led_on = false; resting = false; left_ms = 0;
        return;
    }
    if (cur < 0) { start_next(); return; }

    if (!resting && !(active & (1u << cur))) {          /* this code just cleared: stop it, short pause */
        led_set(LED_FAULT, false);
        led_on = false;
        resting = true;
        left_ms = GAP_MS * 3u;
        return;
    }
    if (left_ms > ms) { left_ms -= ms; return; }

    if (resting) { start_next(); return; }
    if (led_on) {
        led_on = false;
        led_set(LED_FAULT, false);
        pulse++;
        if (flash_ms(cur, pulse) == 0u) { resting = true; left_ms = REST_MS; }
        else                            { left_ms = GAP_MS; }
    } else {
        led_on = true;
        led_set(LED_FAULT, true);
        left_ms = flash_ms(cur, pulse);
    }
}

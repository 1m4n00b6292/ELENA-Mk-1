/**
 * @file    spi_link.c
 * @brief   SPI1 slave link to the Pi, see spi_link.h.
 */
#include "spi_link.h"
#include <string.h>
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "bsp.h"
#include "params.h"

extern SPI_HandleTypeDef hspi1;

#define PRIO_LINK     (tskIDLE_PRIORITY + 6)    /* above everything but the timer task: DRDY fast */
#define STACK_LINK    512u
#define LOG_LEN       32u
#define PARAMQ_LEN    4u
#define LED_DIV       10u                        /* LED_4 toggles every 10 valid frames */

static TaskHandle_t       task;
static const link_app_t  *app;

static uint8_t rx_buf[SP_FRAME_LEN] __attribute__((aligned(4)));
static uint8_t tx_buf[SP_FRAME_LEN] __attribute__((aligned(4)));
static uint8_t last_rx[SP_FRAME_LEN];

static volatile bool     xfer_done, xfer_err;
static volatile uint32_t t_nss_rise;

static spi_link_stats_t  st;
static uint32_t          last_valid_ms;
static bool              any_valid;

static uint8_t  tx_seq;
static uint8_t  ack_seq, ack_result;

static sp_param_reply_t  paramq[PARAMQ_LEN];
static uint8_t           pq_head, pq_count;

static spi_link_log_t    logbuf[LOG_LEN];
static volatile uint32_t log_wr;      /* total entries written */
static uint32_t          log_rd;      /* total entries read */

/* ------------------------------------------------------------------ DRDY and NSS */
static inline void drdy(bool high)
{
    HAL_GPIO_WritePin(SPI1_DRDY_GPIO_Port, SPI1_DRDY_Pin, high ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

static void nss_exti_init(void)
{
    /* EXTI4 on PA4 (SPI1_NSS stays in alternate-function mode; the EXTI sees the pin's input path). */
    EXTI->EXTICR[1] = (EXTI->EXTICR[1] & ~EXTI_EXTICR2_EXTI4_Msk) | (0x00u << EXTI_EXTICR2_EXTI4_Pos);  /* port A */
    EXTI->RTSR1 |= EXTI_RTSR1_RT4;
    EXTI->FTSR1 |= EXTI_FTSR1_FT4;
    EXTI->RPR1   = EXTI_RPR1_RPIF4;
    EXTI->FPR1   = EXTI_FPR1_FPIF4;
    EXTI->IMR1  |= EXTI_IMR1_IM4;
    HAL_NVIC_SetPriority(EXTI4_IRQn, 5, 0);
    HAL_NVIC_EnableIRQ(EXTI4_IRQn);
}

void EXTI4_IRQHandler(void)
{
    const uint32_t rise = EXTI->RPR1 & EXTI_RPR1_RPIF4;
    const uint32_t fall = EXTI->FPR1 & EXTI_FPR1_FPIF4;
    EXTI->RPR1 = rise;
    EXTI->FPR1 = fall;
    if (fall) {
        drdy(false);                                   /* the Pi has started reading this frame */
    }
    if (rise && (GPIOA->IDR & GPIO_PIN_4)) {           /* NSS back high: transfer over */
        t_nss_rise = time_us();
        BaseType_t woken = pdFALSE;
        if (task) { vTaskNotifyGiveFromISR(task, &woken); }
        portYIELD_FROM_ISR(woken);
    }
}

void spi_link_on_done(bool error)
{
    if (error) { xfer_err = true; } else { xfer_done = true; }
}

/* ------------------------------------------------------------------ frame handling */
static void log_frame(const sp_cmd_t *c, uint8_t ack)
{
    spi_link_log_t *e = &logbuf[log_wr % LOG_LEN];
    e->t_ms = time_ms();
    e->type = c->type;
    e->seq  = c->seq;
    e->len  = c->len;
    e->ack  = ack;
    log_wr++;
}

static void queue_param(uint16_t id, uint8_t status, float value)
{
    if (pq_count == PARAMQ_LEN) { pq_head = (uint8_t)((pq_head + 1u) % PARAMQ_LEN); pq_count--; }   /* drop oldest */
    paramq[(pq_head + pq_count) % PARAMQ_LEN] = (sp_param_reply_t){ .id = id, .status = status, .value = value };
    pq_count++;
}

static bool armed(void) { return app && app->is_armed && app->is_armed(); }

static bool reboot_pending;

static sp_ack_t handle(const sp_cmd_t *c)
{
    float v = 0.0f;
    switch (c->type) {
    case SP_T_POLL:
        return SP_ACK_OK;
    case SP_T_GET_PARAM: {
        const prm_status_t s = param_get_checked(c->u.get_param.id, &v);
        queue_param(c->u.get_param.id, (uint8_t)s, v);
        return SP_ACK_OK;
    }
    case SP_T_SET_PARAM: {
        prm_status_t s = armed() ? PRM_ARMED : param_set(c->u.set_param.id, c->u.set_param.value);
        (void)param_get_checked(c->u.set_param.id, &v);
        queue_param(c->u.set_param.id, (uint8_t)s, v);
        return SP_ACK_OK;
    }
    case SP_T_SAVE_PARAMS: {
        if (armed()) { return SP_ACK_REFUSED; }
        /* Erasing flash busy-waits a few ms: drop to the lowest priority meanwhile so the IMU and CAN
         * tasks keep running. The Pi just sees DRDY come back a little later. */
        vTaskPrioritySet(NULL, tskIDLE_PRIORITY + 1);
        const bool ok = params_save();
        vTaskPrioritySet(NULL, PRIO_LINK);
        return ok ? SP_ACK_OK : SP_ACK_REFUSED;
    }
    case SP_T_REBOOT:
        if (armed() || c->u.reboot.target != 0u) { return SP_ACK_REFUSED; }   /* bootloader: not yet */
        reboot_pending = true;
        return SP_ACK_OK;
    default:
        return (app && app->on_command) ? app->on_command(c) : SP_ACK_REFUSED;
    }
}

static void build_response(void)
{
    if (pq_count) {
        const sp_param_reply_t r = paramq[pq_head];
        pq_head = (uint8_t)((pq_head + 1u) % PARAMQ_LEN);
        pq_count--;
        sp_build_param_reply(tx_buf, tx_seq++, pq_count ? SP_FLAG_PARAM_WAIT : 0u, &r);
        st.param_replies++;
        return;
    }
    sp_telemetry_t t;
    memset(&t, 0, sizeof(t));
    if (app && app->fill_telemetry) { app->fill_telemetry(&t); }
    t.ack_seq = ack_seq;
    t.ack_result = ack_result;
    sp_build_telemetry(tx_buf, tx_seq++, t.faults ? SP_FLAG_FAULTS : 0u, &t);
}

static void arm_dma(void)
{
    xfer_done = false;
    xfer_err  = false;
    if (HAL_SPI_TransmitReceive_DMA(&hspi1, tx_buf, rx_buf, SP_FRAME_LEN) != HAL_OK) {
        st.rearm_fails++;
        (void)HAL_SPI_Abort(&hspi1);
        if (HAL_SPI_TransmitReceive_DMA(&hspi1, tx_buf, rx_buf, SP_FRAME_LEN) != HAL_OK) {
            return;                                    /* DRDY stays low: the Pi waits, we retry below */
        }
    }
    drdy(true);
}

static void link_task(void *arg)
{
    (void)arg;
    unsigned led_n = 0;
    build_response();
    arm_dma();

    for (;;) {
        const uint32_t got = ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(100));
        if (!got) {
            if (hspi1.State == HAL_SPI_STATE_READY) {  /* never armed (re-arm failed): try again */
                (void)HAL_SPI_Abort(&hspi1);
                arm_dma();
            }
            continue;
        }
        st.transfers++;

        /* NSS rising and the SPI end-of-transfer interrupt come from different IRQs at the same
         * priority: give the completion callback up to 200 us to land before calling it short. */
        const uint32_t t0 = time_us();
        const uint32_t t_wake = t0 - t_nss_rise;
        while (!xfer_done && !xfer_err && (time_us() - t0) < 200u) { }
        const uint32_t t1 = time_us();

        if (xfer_done && !xfer_err) {
            memcpy(last_rx, rx_buf, SP_FRAME_LEN);
            sp_cmd_t c;
            sp_ack_t a = sp_parse_cmd(last_rx, &c);
            if (a == SP_ACK_OK) {
                a = handle(&c);
                st.frames_ok++;
                last_valid_ms = time_ms();
                any_valid = true;
                if (++led_n >= LED_DIV) { led_n = 0; led_toggle(LED_LINK); }
            }
            switch (a) {
            case SP_ACK_BAD_CRC:      st.bad_crc++; break;
            case SP_ACK_UNKNOWN_TYPE: st.unknown_type++; break;
            case SP_ACK_BAD_LEN:      st.bad_len++; break;
            case SP_ACK_BAD_KEY:      st.bad_key++; break;
            case SP_ACK_REFUSED:      st.refused++; break;
            default: break;
            }
            ack_seq = c.seq;
            ack_result = (uint8_t)a;
            log_frame(&c, (uint8_t)a);
        } else {
            /* Not exactly 64 bytes (NSS rose early) or an SPI error: throw the transfer away. Abort
             * also flushes the SPI FIFOs, so the next frame starts aligned. ACK_SEQ stays. */
            st.short_sr      = SPI1->SR;
            st.short_cr1     = SPI1->CR1;
            st.short_rx_left = (uint16_t)(GPDMA1_Channel0->CBR1 & 0xFFFFu);
            st.short_tx_left = (uint16_t)(GPDMA1_Channel1->CBR1 & 0xFFFFu);
            (void)HAL_SPI_Abort(&hspi1);
            st.short_xfers++;
            ack_result = SP_ACK_SHORT;
            const sp_cmd_t none = { .type = 0xFF, .seq = ack_seq };
            log_frame(&none, SP_ACK_SHORT);
        }

        build_response();
        const uint32_t t2 = time_us();
        arm_dma();
        const uint32_t t3 = time_us();
        if (t_wake > st.t_wake_max)       { st.t_wake_max = t_wake; }
        if (t1 - t0 > st.t_wait_max)      { st.t_wait_max = t1 - t0; }
        if (t2 - t1 > st.t_build_max)     { st.t_build_max = t2 - t1; }
        if (t3 - t2 > st.t_arm_max)       { st.t_arm_max = t3 - t2; }
        const uint32_t dt = t3 - t_nss_rise;
        st.turnaround_last_us = dt;
        if (dt > st.turnaround_max_us) { st.turnaround_max_us = dt; }

        if (reboot_pending) {
            vTaskDelay(pdMS_TO_TICKS(30));             /* let the Pi read the ACK first */
            NVIC_SystemReset();
        }
    }
}

/* ------------------------------------------------------------------ API */
void spi_link_start(const link_app_t *a)
{
    app = a;
    drdy(false);
    BaseType_t ok = xTaskCreate(link_task, "link", STACK_LINK, NULL, PRIO_LINK, &task);
    configASSERT(ok == pdPASS);
    nss_exti_init();
}

void spi_link_get_stats(spi_link_stats_t *out)
{
    taskENTER_CRITICAL();
    *out = st;
    taskEXIT_CRITICAL();
}

void spi_link_clear_stats(void)
{
    taskENTER_CRITICAL();
    memset(&st, 0, sizeof(st));
    taskEXIT_CRITICAL();
}

uint32_t spi_link_ms_since_valid(void)
{
    return any_valid ? time_ms() - last_valid_ms : UINT32_MAX;
}

bool spi_link_log_next(spi_link_log_t *out, uint32_t *lost)
{
    const uint32_t wr = log_wr;
    *lost = 0;
    if (log_rd == wr) { return false; }
    if (wr - log_rd > LOG_LEN) { *lost = wr - log_rd - LOG_LEN; log_rd = wr - LOG_LEN; }
    taskENTER_CRITICAL();
    *out = logbuf[log_rd % LOG_LEN];
    taskEXIT_CRITICAL();
    log_rd++;
    return true;
}

void spi_link_last_tx(uint8_t out[SP_FRAME_LEN])
{
    taskENTER_CRITICAL();
    memcpy(out, tx_buf, SP_FRAME_LEN);
    taskEXIT_CRITICAL();
}

void spi_link_last_rx(uint8_t out[SP_FRAME_LEN])
{
    taskENTER_CRITICAL();
    memcpy(out, last_rx, SP_FRAME_LEN);
    taskEXIT_CRITICAL();
}

void spi_link_pin_probe(uint32_t ms, uint32_t edges[4])
{
    static const uint32_t pins[4] = { GPIO_PIN_4, GPIO_PIN_5, GPIO_PIN_7, GPIO_PIN_6 };
    for (int i = 0; i < 4; i++) { edges[i] = 0; }
    uint32_t prev = GPIOA->IDR;
    const uint32_t t0 = time_ms();
    while (time_ms() - t0 < ms) {
        wdt_kick();                                  /* the scheduler is suspended: hb cannot kick */
        for (int k = 0; k < 1000; k++) {             /* tight inner loop, check the time now and then */
            const uint32_t now = GPIOA->IDR;
            const uint32_t chg = now ^ prev;
            prev = now;
            if (chg) {
                for (int i = 0; i < 4; i++) { if (chg & pins[i]) { edges[i]++; } }
            }
        }
    }
}

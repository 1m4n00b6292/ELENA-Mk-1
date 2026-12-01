/**
 * @file    uart_dma.c
 * @brief   USART1 DMA driver, see uart_dma.h.
 */
#include "uart_dma.h"
#include <stdarg.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>
#include "semphr.h"
#include "stream_buffer.h"
#include "task.h"
#include "bsp_dbg.h"
#include "main.h"
#include "bsp_time.h"

extern UART_HandleTypeDef huart1;

/* ------------------------------------------------------------------ TX state */
static uint8_t           tx_ring[UART_TX_RING_SIZE];
static volatile uint32_t tx_head;          /* written by tasks (under tx_mutex)      */
static volatile uint32_t tx_tail;          /* advanced by the TX-complete ISR        */
static volatile uint32_t tx_chunk;         /* length of the DMA transfer in flight   */
static volatile bool     tx_busy;
static SemaphoreHandle_t tx_mutex;         /* one writer at a time, keeps lines whole */
static SemaphoreHandle_t tx_space;         /* given by the ISR whenever bytes left   */
static volatile uint32_t tx_progress_ms;   /* last time a DMA chunk started or finished */

#define TX_STALL_MS  50u                   /* margin on top of the chunk's own time on the wire (87 us per
                                            * byte at 115200): longer with data pending = HAL/DMA stuck */

/* ------------------------------------------------------------------ RX state */
static uint8_t              rx_dma[UART_RX_DMA_SIZE];
static uint16_t             rx_pos;        /* bytes of rx_dma already copied out */
static StreamBufferHandle_t rx_stream;
static bool                 rx_dead;       /* the watchdog found RX not running ...        */
static TickType_t           rx_dead_since; /* ... first at this tick                        */

#define UART_RX_ERR_FLAGS  (USART_ISR_PE | USART_ISR_FE | USART_ISR_NE | USART_ISR_ORE)
#define UART_RX_ERR_CLEAR  (USART_ICR_PECF | USART_ICR_FECF | USART_ICR_NECF | USART_ICR_ORECF)
#define UART_RX_POLL_TICKS pdMS_TO_TICKS(20)   /* uart_read checks the receiver at least this often */

static uart_stats_t stats;
static bool         ready;

static inline uint32_t tx_used(void) { return (tx_head - tx_tail) % UART_TX_RING_SIZE; }
static inline uint32_t tx_free(void) { return UART_TX_RING_SIZE - 1u - tx_used(); }

/* Start the next DMA chunk if idle. Caller masks interrupts (task) or is the ISR. */
static void tx_kick_locked(void)
{
    if (tx_busy || tx_head == tx_tail) {
        return;
    }
    const uint32_t tail = tx_tail;
    const uint32_t head = tx_head;
    const uint32_t len  = (head > tail) ? (head - tail) : (UART_TX_RING_SIZE - tail);  /* up to the wrap */
    tx_chunk = len;
    tx_busy  = true;
    if (HAL_UART_Transmit_DMA(&huart1, &tx_ring[tail], (uint16_t)len) != HAL_OK) {
        tx_busy = false;   /* retried on the next write; tx_check_stall() if it keeps failing */
    } else {
        tx_progress_ms = time_ms();
    }
}

/* TX self-healing, the TX twin of rx_watchdog(): data pending but nothing moved for longer than the
 * chunk needs on the wire: abort whatever the HAL thinks is running and start again. Tasks only
 * (HAL_UART_AbortTransmit polls the DMA abort). Without it, one lost TX-complete interrupt, or a HAL
 * left in BUSY_TX, would silence the console for good. */
static void tx_check_stall(void)
{
    if (tx_head == tx_tail && !tx_busy) {
        return;
    }
    const uint32_t allowed = (tx_busy ? (tx_chunk * 87u) / 1000u : 0u) + TX_STALL_MS;
    if (time_ms() - tx_progress_ms < allowed) {
        return;
    }
    (void)HAL_UART_AbortTransmit(&huart1);
    taskENTER_CRITICAL();
    stats.tx_restarts++;
    tx_busy = false;
    tx_progress_ms = time_ms();
    tx_kick_locked();
    taskEXIT_CRITICAL();
}

/* Count and clear line errors (framing, noise, parity, overrun). With EIE off they no longer stop the
 * reception, but the flags stay set until cleared. */
static void rx_take_errors(void)
{
    const uint32_t isr = USART1->ISR;
    if (isr & UART_RX_ERR_FLAGS) {
        USART1->ICR = UART_RX_ERR_CLEAR;
        stats.rx_errors++;
    }
}

/* Start a receive-to-idle DMA reception. Called from the RX event / error ISRs and from the watchdog
 * (with ISRs masked). If it fails, RxState stays READY and the watchdog in uart_read retries. */
static void rx_arm(void)
{
    rx_pos = 0;
    rx_take_errors();
    if (HAL_UARTEx_ReceiveToIdle_DMA(&huart1, rx_dma, UART_RX_DMA_SIZE) != HAL_OK) {
        stats.rx_arm_fails++;
        return;
    }
    /* Do NOT let line errors abort the reception. With EIE set, the HAL treats any framing/noise error
     * in DMA mode as "blocking": it ends the reception, aborts the DMA and relies on a chain of
     * callbacks (DMA suspend IRQ -> UART_DMAAbortOnError -> HAL_UART_ErrorCallback) to get it restarted.
     * One glitched bit from the host (a garbled character) then could leave RX stopped for good.
     * A console wants the opposite: take the bad byte, keep receiving. The DMA keeps running on errors
     * because CR3.DDRE is 0, and the flags are counted in rx_take_errors(). */
    ATOMIC_CLEAR_BIT(USART1->CR3, USART_CR3_EIE);
}

/* Put the RX DMA channel back to idle whatever state the HAL left it in (for example stuck in ABORT
 * because the suspend interrupt that finishes an abort never came). ISRs must be masked. */
static void rx_dma_force_idle(void)
{
    DMA_HandleTypeDef  *hdma = huart1.hdmarx;
    DMA_Channel_TypeDef *ch  = hdma->Instance;

    ATOMIC_CLEAR_BIT(USART1->CR3, USART_CR3_DMAR | USART_CR3_EIE);
    ATOMIC_CLEAR_BIT(USART1->CR1, USART_CR1_IDLEIE);
    if (ch->CCR & DMA_CCR_EN) {
        ch->CCR |= DMA_CCR_SUSP;                          /* RESET is only allowed once suspended */
        for (uint32_t spin = 0; spin < 10000u && !(ch->CSR & DMA_CSR_SUSPF); spin++) { }
    }
    ch->CCR  = (ch->CCR & ~(DMA_CCR_SUSP | DMA_CCR_SUSPIE)) | DMA_CCR_RESET;
    ch->CFCR = DMA_CFCR_TCF | DMA_CFCR_HTF | DMA_CFCR_DTEF | DMA_CFCR_ULEF | DMA_CFCR_USEF |
               DMA_CFCR_SUSPF | DMA_CFCR_TOF;
    hdma->State     = HAL_DMA_STATE_READY;
    hdma->ErrorCode = HAL_DMA_ERROR_NONE;
    __HAL_UNLOCK(hdma);

    huart1.RxState       = HAL_UART_STATE_READY;
    huart1.ReceptionType = HAL_UART_RECEPTION_STANDARD;
    USART1->ICR = UART_RX_ERR_CLEAR | USART_ICR_IDLECF;
}

/* Self-healing: if the receiver has been found not running for 10 ms or more (long enough that a restart
 * the ISRs are about to do is never raced), reset the DMA channel and start again. Runs in the reader task. */
static void rx_watchdog(void)
{
    const TickType_t now = xTaskGetTickCount();
    taskENTER_CRITICAL();                                 /* masks USART1 and GPDMA ISRs (prio 8 > 5) */
    const bool running = (huart1.RxState == HAL_UART_STATE_BUSY_RX) &&
                         (huart1.hdmarx->Instance->CCR & DMA_CCR_EN) &&
                         (USART1->CR3 & USART_CR3_DMAR);
    if (running) {
        rx_dead = false;
    } else if (!rx_dead) {
        rx_dead       = true;
        rx_dead_since = now;
    } else if ((now - rx_dead_since) >= pdMS_TO_TICKS(10)) {
        rx_dead = false;
        stats.rx_restarts++;
        rx_dma_force_idle();
        rx_arm();
    }
    taskEXIT_CRITICAL();
}

/* Overrun detection off: if the DMA ever falls behind, the old byte is overwritten instead of the USART
 * raising ORE (which, like any error, used to stop the reception). OVRDIS can only change with UE = 0. */
static void rx_disable_overrun(void)
{
    if (USART1->CR3 & USART_CR3_OVRDIS) {
        return;
    }
    ATOMIC_CLEAR_BIT(USART1->CR1, USART_CR1_UE);
    ATOMIC_SET_BIT(USART1->CR3, USART_CR3_OVRDIS);
    ATOMIC_SET_BIT(USART1->CR1, USART_CR1_UE);
    for (uint32_t spin = 0; spin < 100000u &&
         (USART1->ISR & (USART_ISR_TEACK | USART_ISR_REACK)) != (USART_ISR_TEACK | USART_ISR_REACK); spin++) { }
}

void uart_dma_init(void)
{
    if (ready) {
        return;
    }
    tx_mutex  = xSemaphoreCreateMutex();
    tx_space  = xSemaphoreCreateBinary();
    rx_stream = xStreamBufferCreate(UART_RX_STREAM_SIZE, 1);
    configASSERT(tx_mutex && tx_space && rx_stream);
    dbg_flush();           /* let the polled banner finish before DMA takes the TX line */
    rx_disable_overrun();  /* toggles UE, so only after the banner is out */
    ready = true;
    taskENTER_CRITICAL();
    rx_arm();
    taskEXIT_CRITICAL();
}

size_t uart_write(const void *data, size_t len, TickType_t timeout)
{
    const uint8_t *p = (const uint8_t *)data;
    size_t done = 0;

    if (!ready || len == 0u) {
        return 0;
    }
    if (xSemaphoreTake(tx_mutex, timeout) != pdTRUE) {
        stats.tx_dropped += len;
        return 0;
    }
    while (done < len) {
        uint32_t room = tx_free();
        if (room == 0u) {
            /* Wait in 20 ms slices so a stuck transmitter is noticed and restarted. */
            const TickType_t start = xTaskGetTickCount();
            bool got = false;
            while (!got) {
                got = xSemaphoreTake(tx_space, pdMS_TO_TICKS(20)) == pdTRUE;
                if (!got) {
                    tx_check_stall();
                    if (tx_free() > 0u) { got = true; }
                    else if (timeout != portMAX_DELAY && (xTaskGetTickCount() - start) >= timeout) { break; }
                }
            }
            if (!got) {
                break;
            }
            continue;
        }
        const uint32_t head = tx_head;
        uint32_t n = (uint32_t)(len - done);
        if (n > room)                           { n = room; }
        if (n > UART_TX_RING_SIZE - head)       { n = UART_TX_RING_SIZE - head; }
        memcpy(&tx_ring[head], &p[done], n);
        done += n;

        taskENTER_CRITICAL();
        tx_head = (head + n) % UART_TX_RING_SIZE;
        tx_kick_locked();
        taskEXIT_CRITICAL();
    }
    stats.tx_bytes   += (uint32_t)done;
    stats.tx_dropped += (uint32_t)(len - done);
    tx_check_stall();                       /* also catches a kick that the HAL refused */
    xSemaphoreGive(tx_mutex);
    return done;
}

/* Copy s, turning "\n" into "\r\n", then hand to uart_write in one go so lines stay whole. */
static void write_crlf(const char *s, size_t len)
{
    char   buf[224];
    size_t n = 0;
    for (size_t i = 0; i < len; i++) {
        if (s[i] == '\n') {
            buf[n++] = '\r';
        }
        buf[n++] = s[i];
        if (n >= sizeof(buf) - 2u) {
            (void)uart_write(buf, n, pdMS_TO_TICKS(100));
            n = 0;
        }
    }
    if (n) {
        (void)uart_write(buf, n, pdMS_TO_TICKS(100));
    }
}

void uart_puts(const char *s)
{
    write_crlf(s, strlen(s));
}

void uart_printf(const char *fmt, ...)
{
    char    line[193];
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(line, sizeof(line), fmt, ap);
    va_end(ap);
    if (n < 0) {
        return;
    }
    if ((size_t)n >= sizeof(line)) {
        n = (int)sizeof(line) - 1;
    }
    write_crlf(line, (size_t)n);
}

void uart_flush(TickType_t timeout)
{
    const TickType_t start = xTaskGetTickCount();
    while ((tx_busy || tx_head != tx_tail) && (xTaskGetTickCount() - start) < timeout) {
        vTaskDelay(1);
    }
    while (!(USART1->ISR & USART_ISR_TC) && (xTaskGetTickCount() - start) < timeout) {
        taskYIELD();
    }
}

size_t uart_read(void *buf, size_t max, TickType_t timeout)
{
    if (!ready) {
        return 0;
    }
    /* Wait in slices so the RX watchdog runs at least every UART_RX_POLL_TICKS, even when the
     * caller waits forever. */
    const TickType_t start = xTaskGetTickCount();
    for (;;) {
        rx_watchdog();
        const TickType_t waited = xTaskGetTickCount() - start;
        TickType_t slice = (timeout == portMAX_DELAY) ? UART_RX_POLL_TICKS
                         : (waited >= timeout ? 0 : timeout - waited);
        if (slice > UART_RX_POLL_TICKS) {
            slice = UART_RX_POLL_TICKS;
        }
        const size_t n = xStreamBufferReceive(rx_stream, buf, max, slice);
        if (n > 0u || (timeout != portMAX_DELAY && (xTaskGetTickCount() - start) >= timeout)) {
            return n;
        }
    }
}

void uart_get_stats(uart_stats_t *out)
{
    taskENTER_CRITICAL();
    *out = stats;
    taskEXIT_CRITICAL();
}

/* ------------------------------------------------------------------ ISR side */

void uart_dma_on_tx_cplt(void)
{
    BaseType_t woken = pdFALSE;
    tx_tail = (tx_tail + tx_chunk) % UART_TX_RING_SIZE;
    tx_busy = false;
    tx_progress_ms = time_ms();
    tx_kick_locked();
    xSemaphoreGiveFromISR(tx_space, &woken);
    portYIELD_FROM_ISR(woken);
}

/* HAL calls this on IDLE, on half transfer and on transfer complete, with Size = bytes written
 * into rx_dma so far. Only the new part since the last call is copied. In normal (non-circular)
 * DMA mode the reception has stopped after IDLE or complete (RxState back to READY): re-arm. */
static volatile uint32_t last_rx_ms;
static volatile bool     any_rx;

bool uart_rx_activity(uint32_t *ms_ago)
{
    if (!any_rx) { return false; }
    *ms_ago = time_ms() - last_rx_ms;
    return true;
}

/* ---- RX pin diagnostics: is anything toggling PB15 at all, and is the receiver set up to take it?
 * EXTI15 on PB15 falling edges (a start bit). The input path works in alternate-function mode, so this
 * sees the pin without disturbing USART1. To keep the IRQ load near zero, the ISR masks the line again
 * after one edge; uart_rx_pin_activity() (heartbeat task, every 20 ms) re-arms it. */
static volatile uint32_t pin_edge_ms;
static volatile bool     any_pin_edge;
static volatile uint32_t pin_edges;

void uart_rx_pin_diag_init(void)
{
    __HAL_RCC_GPIOB_CLK_ENABLE();
    EXTI->EXTICR[3] = (EXTI->EXTICR[3] & ~EXTI_EXTICR4_EXTI15_Msk) | (0x01u << EXTI_EXTICR4_EXTI15_Pos);  /* port B */
    EXTI->RTSR1 &= ~EXTI_RTSR1_RT15;
    EXTI->FTSR1 |= EXTI_FTSR1_FT15;
    EXTI->FPR1   = EXTI_FPR1_FPIF15;
    EXTI->IMR1  |= EXTI_IMR1_IM15;
    HAL_NVIC_SetPriority(EXTI15_IRQn, 8, 0);
    HAL_NVIC_EnableIRQ(EXTI15_IRQn);
}

void EXTI15_IRQHandler(void)
{
    EXTI->FPR1   = EXTI_FPR1_FPIF15;
    EXTI->IMR1  &= ~EXTI_IMR1_IM15;        /* one edge is enough; re-armed from the task */
    pin_edge_ms  = time_ms();
    any_pin_edge = true;
    pin_edges++;
}

bool uart_rx_pin_activity(uint32_t *ms_ago)
{
    EXTI->IMR1 |= EXTI_IMR1_IM15;          /* re-arm */
    if (!any_pin_edge) { return false; }
    *ms_ago = time_ms() - pin_edge_ms;
    return true;
}

uint32_t uart_rx_pin_edges(void) { return pin_edges; }

bool uart_rx_receiver_ok(void)
{
    return (USART1->CR1 & USART_CR1_UE) && (USART1->CR1 & USART_CR1_RE) && (USART1->CR3 & USART_CR3_DMAR) &&
           huart1.hdmarx != NULL && (huart1.hdmarx->Instance->CCR & DMA_CCR_EN) &&
           huart1.RxState == HAL_UART_STATE_BUSY_RX;
}

void uart_dma_on_rx_event(uint16_t size)
{
    BaseType_t woken = pdFALSE;
    rx_take_errors();
    if (size > rx_pos) {
        last_rx_ms = time_ms();
        any_rx = true;
        const size_t n    = (size_t)(size - rx_pos);
        const size_t sent = xStreamBufferSendFromISR(rx_stream, &rx_dma[rx_pos], n, &woken);
        stats.rx_bytes   += (uint32_t)n;
        stats.rx_dropped += (uint32_t)(n - sent);
        rx_pos = size;
    }
    if (huart1.RxState == HAL_UART_STATE_READY) {
        rx_arm();
    }
    portYIELD_FROM_ISR(woken);
}

void uart_dma_on_error(void)
{
    stats.rx_errors++;
    /* With EIE off (see rx_arm) line errors no longer come here; a GPDMA transfer error still can.
     * The HAL has ended the reception: restart it. If that fails, the watchdog in uart_read retries.
     * A TX error is not expected without flow control; free the ring so writers do not hang. */
    if (huart1.RxState == HAL_UART_STATE_READY) {
        rx_arm();
    }
    if (tx_busy && huart1.gState == HAL_UART_STATE_READY) {
        tx_busy = false;
        tx_tail = tx_head;
        BaseType_t woken = pdFALSE;
        xSemaphoreGiveFromISR(tx_space, &woken);
        portYIELD_FROM_ISR(woken);
    }
}

/* ------------------------------------------------------------------ newlib hook */

/* printf() lands here. Before the scheduler runs (or from an ISR) it falls back to the polled
 * BSP output. From tasks prefer uart_printf(): newlib's printf is not task-safe in this build. */
int _write(int fd, char *ptr, int len)
{
    (void)fd;
    if (ready && xTaskGetSchedulerState() == taskSCHEDULER_RUNNING && __get_IPSR() == 0u) {
        write_crlf(ptr, (size_t)len);
    } else {
        for (int i = 0; i < len; i++) {
            if (ptr[i] == '\n') {
                dbg_putc('\r');
            }
            dbg_putc(ptr[i]);
        }
    }
    return len;
}

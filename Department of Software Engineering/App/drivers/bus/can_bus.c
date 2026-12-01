/**
 * @file    can_bus.c
 * @brief   FDCAN1 driver, see can_bus.h.
 */
#include "can_bus.h"
#include <string.h>
#include "queue.h"
#include "task.h"
#include "bsp_time.h"
#include "main.h"

extern FDCAN_HandleTypeDef hfdcan1;

typedef struct { uint16_t lo, hi; uint32_t fifo; } id_range_t;

static const id_range_t rx_ranges[] = {
    { 0x081, 0x084, FDCAN_FILTER_TO_RXFIFO0 },   /* FAULT_EVENT */
    { 0x281, 0x284, FDCAN_FILTER_TO_RXFIFO0 },   /* FEEDBACK    */
    { 0x301, 0x304, FDCAN_FILTER_TO_RXFIFO1 },   /* STATUS      */
    { 0x581, 0x584, FDCAN_FILTER_TO_RXFIFO1 },   /* PARAM_RESP  */
    { 0x701, 0x704, FDCAN_FILTER_TO_RXFIFO1 },   /* BOOT        */
};

typedef struct { uint16_t id; uint8_t dlc; uint8_t data[8]; } tx_item_t;

static QueueHandle_t     rx_queue;
static tx_item_t         tx_ring[CAN_TX_RING_LEN];
static volatile uint32_t tx_head, tx_tail;
static can_status_t      st;
static bool              started;

static const uint32_t dlc_code[9] = {
    FDCAN_DLC_BYTES_0, FDCAN_DLC_BYTES_1, FDCAN_DLC_BYTES_2, FDCAN_DLC_BYTES_3, FDCAN_DLC_BYTES_4,
    FDCAN_DLC_BYTES_5, FDCAN_DLC_BYTES_6, FDCAN_DLC_BYTES_7, FDCAN_DLC_BYTES_8,
};

/* Move frames from the ring to free hardware TX buffers. Caller masks interrupts or is the ISR. */
static void tx_pump_locked(void)
{
    while (tx_tail != tx_head && HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan1) > 0u) {
        const tx_item_t *it = &tx_ring[tx_tail];
        FDCAN_TxHeaderTypeDef h = {
            .Identifier          = it->id,
            .IdType              = FDCAN_STANDARD_ID,
            .TxFrameType         = FDCAN_DATA_FRAME,
            .DataLength          = dlc_code[it->dlc],
            .ErrorStateIndicator = FDCAN_ESI_ACTIVE,
            .BitRateSwitch       = FDCAN_BRS_OFF,
            .FDFormat            = FDCAN_CLASSIC_CAN,
            .TxEventFifoControl  = FDCAN_NO_TX_EVENTS,
            .MessageMarker       = 0,
        };
        if (HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &h, it->data) != HAL_OK) {
            break;
        }
        tx_tail = (tx_tail + 1u) % CAN_TX_RING_LEN;
        st.tx_frames++;
    }
}

bool can_bus_start(can_mode_t mode)
{
    if (rx_queue == NULL) {
        rx_queue = xQueueCreate(CAN_RX_QUEUE_LEN, sizeof(can_frame_t));
        configASSERT(rx_queue);
    }
    if (started) {
        (void)HAL_FDCAN_Stop(&hfdcan1);
        started = false;
    }
    taskENTER_CRITICAL();
    tx_head = tx_tail = 0;
    taskEXIT_CRITICAL();
    (void)xQueueReset(rx_queue);

    hfdcan1.Init.Mode = (mode == CAN_MODE_LOOPBACK) ? FDCAN_MODE_INTERNAL_LOOPBACK
                      : (mode == CAN_MODE_SILENT)   ? FDCAN_MODE_BUS_MONITORING
                                                    : FDCAN_MODE_NORMAL;
    if (HAL_FDCAN_Init(&hfdcan1) != HAL_OK) {   /* re-init also clears the message RAM */
        return false;
    }

    for (uint32_t i = 0; i < sizeof(rx_ranges) / sizeof(rx_ranges[0]); i++) {
        const FDCAN_FilterTypeDef f = {
            .IdType       = FDCAN_STANDARD_ID,
            .FilterIndex  = i,
            .FilterType   = FDCAN_FILTER_RANGE,
            .FilterConfig = rx_ranges[i].fifo,
            .FilterID1    = rx_ranges[i].lo,
            .FilterID2    = rx_ranges[i].hi,
        };
        if (HAL_FDCAN_ConfigFilter(&hfdcan1, &f) != HAL_OK) {
            return false;
        }
    }
    if (HAL_FDCAN_ConfigGlobalFilter(&hfdcan1, FDCAN_REJECT, FDCAN_REJECT,
                                     FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE) != HAL_OK) {
        return false;
    }

    const uint32_t its = FDCAN_IT_RX_FIFO0_NEW_MESSAGE | FDCAN_IT_RX_FIFO1_NEW_MESSAGE
                       | FDCAN_IT_RX_FIFO0_MESSAGE_LOST | FDCAN_IT_RX_FIFO1_MESSAGE_LOST
                       | FDCAN_IT_TX_COMPLETE
                       | FDCAN_IT_BUS_OFF | FDCAN_IT_ERROR_PASSIVE | FDCAN_IT_ERROR_WARNING;
    if (HAL_FDCAN_ActivateNotification(&hfdcan1, its,
                                       FDCAN_TX_BUFFER0 | FDCAN_TX_BUFFER1 | FDCAN_TX_BUFFER2) != HAL_OK) {
        return false;
    }
    st.bus_off = st.error_passive = st.error_warning = false;
    if (HAL_FDCAN_Start(&hfdcan1) != HAL_OK) {
        return false;
    }
    started = true;
    return true;
}

bool can_bus_send(uint16_t id, const uint8_t *data, uint8_t dlc)
{
    if (!started || dlc > 8u || id > 0x7FFu || st.bus_off) {
        return false;
    }
    bool ok = false;
    taskENTER_CRITICAL();
    const uint32_t next = (tx_head + 1u) % CAN_TX_RING_LEN;
    if (next != tx_tail) {
        tx_item_t *it = &tx_ring[tx_head];
        it->id  = id;
        it->dlc = dlc;
        memset(it->data, 0, sizeof(it->data));
        if (dlc) { memcpy(it->data, data, dlc); }
        tx_head = next;
        ok = true;
        tx_pump_locked();
    } else {
        st.tx_dropped++;
    }
    taskEXIT_CRITICAL();
    return ok;
}

bool can_bus_receive(can_frame_t *out, TickType_t timeout)
{
    return rx_queue && xQueueReceive(rx_queue, out, timeout) == pdTRUE;
}

void can_bus_get_status(can_status_t *out)
{
    FDCAN_ErrorCountersTypeDef ec;
    FDCAN_ProtocolStatusTypeDef ps;
    (void)HAL_FDCAN_GetErrorCounters(&hfdcan1, &ec);
    (void)HAL_FDCAN_GetProtocolStatus(&hfdcan1, &ps);
    taskENTER_CRITICAL();
    st.tec           = (uint8_t)ec.TxErrorCnt;
    st.rec           = (uint8_t)ec.RxErrorCnt;
    st.bus_off       = ps.BusOff != 0u;
    st.error_passive = ps.ErrorPassive != 0u;
    st.error_warning = ps.Warning != 0u;
    if (ps.LastErrorCode != FDCAN_PROTOCOL_ERROR_NO_CHANGE) {
        st.last_error = (uint8_t)ps.LastErrorCode;
    }
    *out = st;
    taskEXIT_CRITICAL();
}

void can_bus_recover(void)
{
    if (hfdcan1.Instance->PSR & FDCAN_PSR_BO) {
        CLEAR_BIT(hfdcan1.Instance->CCCR, FDCAN_CCCR_INIT);
    }
}

/* ------------------------------------------------------------------ ISR side */

void can_bus_on_rx(uint32_t fifo)
{
    BaseType_t woken = pdFALSE;
    const uint32_t loc = fifo ? FDCAN_RX_FIFO1 : FDCAN_RX_FIFO0;
    FDCAN_RxHeaderTypeDef h;
    can_frame_t f;

    while (HAL_FDCAN_GetRxFifoFillLevel(&hfdcan1, loc) > 0u) {
        if (HAL_FDCAN_GetRxMessage(&hfdcan1, loc, &h, f.data) != HAL_OK) {
            break;
        }
        f.t_us = time_us();
        f.id   = (uint16_t)h.Identifier;
        f.dlc  = (uint8_t)(h.DataLength > 8u ? 8u : h.DataLength);
        f.fifo = (uint8_t)fifo;
        st.rx_frames++;
        if (xQueueSendFromISR(rx_queue, &f, &woken) != pdTRUE) {
            st.rx_dropped++;
        }
    }
    portYIELD_FROM_ISR(woken);
}

void can_bus_on_tx_complete(void)
{
    tx_pump_locked();
}

void can_bus_on_error_status(uint32_t its)
{
    const uint32_t psr = hfdcan1.Instance->PSR;
    if (its & FDCAN_IT_BUS_OFF) {
        st.bus_off = (psr & FDCAN_PSR_BO) != 0u;
        if (st.bus_off) {
            st.bus_off_count++;
            tx_head = tx_tail;          /* stale setpoints must not go out after recovery */
        }
    }
    if (its & FDCAN_IT_ERROR_PASSIVE) { st.error_passive = (psr & FDCAN_PSR_EP) != 0u; }
    if (its & FDCAN_IT_ERROR_WARNING) { st.error_warning = (psr & FDCAN_PSR_EW) != 0u; }
}

void can_bus_on_fifo_lost(void)
{
    st.rx_hw_lost++;
}

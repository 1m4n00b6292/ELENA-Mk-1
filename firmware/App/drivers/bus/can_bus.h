/**
 * @file    can_bus.h
 * @brief   L2: FDCAN1 in classic CAN 2.0A mode, 250 kbit/s (PA11 RX, PA12 TX).
 *
 * Receive filters (standard IDs, frame spec section "H562 receive filters"):
 *   FIFO0, urgent and 100 Hz:   0x081..0x084 FAULT_EVENT, 0x281..0x284 FEEDBACK
 *   FIFO1, slow:                0x301..0x304 STATUS, 0x581..0x584 PARAM_RESP, 0x701..0x704 BOOT
 *   Everything else, extended IDs and remote frames are rejected in hardware.
 * Both FIFOs are emptied in the ISR into one RTOS queue (32 frames), each frame stamped with time_us().
 * Transmit goes through a 32-frame software ring that refills the 3 hardware TX buffers from the
 * TX-complete interrupt, so a 100 Hz burst of 4 SPEED_CMD + CONTROL never blocks the caller.
 */
#ifndef ELENA_CAN_BUS_H
#define ELENA_CAN_BUS_H

#include <stdbool.h>
#include <stdint.h>
#include "FreeRTOS.h"

#define CAN_RX_QUEUE_LEN   32u
#define CAN_TX_RING_LEN    32u

typedef struct {
    uint32_t t_us;       /**< time_us() when the ISR read it */
    uint16_t id;         /**< 11-bit standard ID */
    uint8_t  dlc;        /**< 0..8 */
    uint8_t  fifo;       /**< 0 or 1 */
    uint8_t  data[8];
} can_frame_t;

typedef enum {
    CAN_MODE_NORMAL = 0,
    CAN_MODE_LOOPBACK,   /**< internal loopback: nothing goes on the bus, used by the self-test */
    CAN_MODE_SILENT,     /**< bus monitoring: receive only, never ACKs or transmits */
} can_mode_t;

typedef struct {
    uint32_t tx_frames;
    uint32_t tx_dropped;     /**< software ring full */
    uint32_t rx_frames;
    uint32_t rx_dropped;     /**< RX queue full */
    uint32_t rx_hw_lost;     /**< hardware FIFO overflowed before the ISR emptied it */
    uint32_t bus_off_count;
    uint8_t  tec, rec;       /**< error counters */
    bool     bus_off;
    bool     error_passive;
    bool     error_warning;
    uint8_t  last_error;     /**< PSR.LEC: 0 none, 1 stuff, 2 form, 3 ack, 4 bit1, 5 bit0, 6 crc */
} can_status_t;

/** Create the queue, configure filters and interrupts, start in @p mode. Call again to switch mode. */
bool can_bus_start(can_mode_t mode);

/** Queue a standard data frame. Never blocks. @return false when the TX ring is full or the bus is off. */
bool can_bus_send(uint16_t id, const uint8_t *data, uint8_t dlc);

/** Next received frame, waiting up to @p timeout. */
bool can_bus_receive(can_frame_t *out, TickType_t timeout);

void can_bus_get_status(can_status_t *out);

/** Leave bus-off: clears INIT; the controller rejoins after 128 x 11 recessive bits (about 5.6 ms).
 *  Policy (when and how often to retry) belongs to the fault manager, not here. */
void can_bus_recover(void);

/* Called from hal_callbacks.c only. */
void can_bus_on_rx(uint32_t fifo);
void can_bus_on_tx_complete(void);
void can_bus_on_error_status(uint32_t its);
void can_bus_on_fifo_lost(void);

#endif /* ELENA_CAN_BUS_H */

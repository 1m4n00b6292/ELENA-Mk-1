/**
 * @file    unidrive.h
 * @brief   L3: the four UNIDRIVE V1 wheel drivers on CAN, as seen from the H562.
 *
 * Sends CONTROL / SPEED_CMD / PARAM_REQ through can_bus (L2) and keeps a per-node picture from the
 * frames the drivers send back: last FEEDBACK and STATUS, unwrapped encoder position, frame ages and
 * error counters. It holds no policy: deciding that a stale or faulted driver means "brake everything"
 * is the L5 fault manager's job, which reads unidrive_get().
 *
 * Threading: unidrive_on_frame() is called by one task (the CAN RX dispatch task). The send functions
 * and unidrive_get() may be called from any task. Short critical sections guard the shared state.
 */
#ifndef ELENA_UNIDRIVE_H
#define ELENA_UNIDRIVE_H

#include <stdbool.h>
#include <stdint.h>
#include "unidrive_proto.h"
#include "can_bus.h"

#define UD_ONLINE_MS        300u    /**< "present" if any frame arrived within this time */

typedef struct {
    bool          online;           /**< any frame within UD_ONLINE_MS (computed in unidrive_get) */
    bool          have_fb, have_status, have_boot;
    uint32_t      fb_age_ms;        /**< since last good FEEDBACK, UINT32_MAX if never */
    uint32_t      status_age_ms;    /**< since last good STATUS or FAULT_EVENT, UINT32_MAX if never */
    ud_feedback_t fb;
    int32_t       enc_pos;          /**< unwrapped encoder count */
    ud_status_t   status;
    uint32_t      boot_version;     /**< raw 4 bytes from the BOOT frame */
    uint8_t       last_param_op;    /**< last PARAM_RESP */
    uint16_t      last_param_index;
    uint32_t      last_param_value;
    bool          param_pending;    /**< a PARAM_RESP arrived and nobody took it yet */
    /* H562 to driver */
    uint8_t       tx_counter;       /**< COUNTER of the last SPEED_CMD sent */
    uint32_t      tx_speed_cmds;
    uint32_t      tx_refused;       /**< CAN TX ring full or bus-off */
    /* driver to H562 */
    uint32_t      rx_feedback, rx_status, rx_fault_events, rx_boot, rx_param;
    uint32_t      crc_errors;       /**< FEEDBACK / STATUS / FAULT_EVENT with a bad CRC-8 */
    uint32_t      dlc_errors;
    uint32_t      status_stale;     /**< STATUS whose COUNTER did not advance */
    uint32_t      echo_lag;         /**< FEEDBACK echo != last SPEED_CMD counter sent */
} ud_node_t;

void unidrive_init(void);

/** Feed one received CAN frame. Frames that are not from a driver are ignored (returns false). */
bool unidrive_on_frame(const can_frame_t *f);

/** Snapshot of node 1..4. @return false for a bad node number. */
bool unidrive_get(uint8_t node, ud_node_t *out);

/** Clear the counters of one node (0 = all). The latest data stays. */
void unidrive_clear_stats(uint8_t node);

/** SPEED_CMD to one node. COUNTER is handled here. FLAGS bit 0 also rebases the local encoder. */
bool unidrive_send_speed(uint8_t node, ud_mode_t mode, int16_t setpoint, uint16_t accel_max, uint8_t flags);
/** CONTROL to one node or all (node 0). */
bool unidrive_send_control(uint8_t cmd, uint8_t node);
/** PARAM_REQ. Answer shows up in ud_node_t (param_pending). */
bool unidrive_send_param(uint8_t node, uint8_t op, uint16_t index, uint32_t value_bits);
/** Take a pending PARAM_RESP, if any. */
bool unidrive_take_param(uint8_t node, ud_param_t *out);

#endif /* ELENA_UNIDRIVE_H */

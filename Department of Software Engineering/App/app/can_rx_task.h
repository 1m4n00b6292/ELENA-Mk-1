/**
 * @file    can_rx_task.h
 * @brief   CAN receive dispatch: takes every frame off the can_bus queue and hands it to unidrive.
 *          Optional monitor prints each frame on the console (canmon).
 */
#ifndef ELENA_CAN_RX_TASK_H
#define ELENA_CAN_RX_TASK_H

#include <stdbool.h>
#include <stdint.h>

void canrx_task_start(void);
void canrx_set_monitor(bool on);
bool canrx_monitor(void);
/** Stop taking frames off the queue (the self-test reads its loopback frames itself). */
void canrx_pause(bool pause);
/** Frames that were not from a driver (should be 0: the hardware filters only pass driver IDs). */
uint32_t canrx_unknown_frames(void);

#endif /* ELENA_CAN_RX_TASK_H */

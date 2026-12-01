/**
 * @file    link_app.h
 * @brief   L4: what the SPI link asks of the application (telemetry content, robot commands).
 *          At L4 the robot cannot be armed: ARM / DRIVE / WHEEL_* are refused, ESTOP and CLEAR_FAULTS
 *          go straight to the drivers. L5 replaces this with the control task's state machine.
 */
#ifndef ELENA_LINK_APP_H
#define ELENA_LINK_APP_H

#include <stdint.h>
#include "spi_link.h"

/* FAULTS bits (frame spec) set at L4 */
#define FLT_IMU_FAIL        (1u << 3)
#define FLT_DRV_OFFLINE(n)  (1u << (4u + (n) - 1u))   /* n = 1..4 */
#define FLT_DRV_FAULT(n)    (1u << (8u + (n) - 1u))
#define FLT_CAN_BUS_OFF     (1u << 12)
#define FLT_CAN_ERR_PASSIVE (1u << 13)
#define FLT_WDT_RESET       (1u << 18)
#define FLT_PARAM_INVALID   (1u << 19)

extern const link_app_t link_app;

/** Same content as the next TELEMETRY frame (for the console `status`). */
void     link_app_snapshot(sp_telemetry_t *t);
uint32_t link_app_faults(void);
/** Clear latched faults that only a CLEAR_FAULTS can clear (WDT_RESET). */
void     link_app_clear_latched(void);

#endif /* ELENA_LINK_APP_H */

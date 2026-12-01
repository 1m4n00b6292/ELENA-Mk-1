/**
 * @file    link_app.h
 * @brief   What the SPI link asks of the application: telemetry content and robot commands, handed to the L5
 *          control task (control_task.h).
 */
#ifndef ELENA_LINK_APP_H
#define ELENA_LINK_APP_H

#include <stdint.h>
#include "spi_link.h"

extern const link_app_t link_app;

/** Same content as the next TELEMETRY frame (for the console `status`). */
void link_app_snapshot(sp_telemetry_t *t);

#endif /* ELENA_LINK_APP_H */

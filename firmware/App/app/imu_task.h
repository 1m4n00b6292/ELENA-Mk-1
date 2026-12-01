/**
 * @file    imu_task.h
 * @brief   1 kHz IMU sampling task. J4 has no interrupt line, so the task polls the ICM-42688 every
 *          tick (1 ms) and publishes the latest sample. Readers (SPI link, tilt check, console) take
 *          a copy with imu_latest(). WHO_AM_I is re-checked every 100 ms, because a sensor that lost
 *          power still returns bytes (0x00 or 0xFF) without any SPI error. On a failed check, or 100 ms of
 *          failed reads, the task starts over with init.
 */
#ifndef ELENA_IMU_TASK_H
#define ELENA_IMU_TASK_H

#include <stdbool.h>
#include <stdint.h>
#include "icm42688.h"

#define IMU_STALE_US   10000u   /**< frame spec IMU_FAIL: no new data for 10 ms */

typedef struct {
    bool         ready;          /**< init passed and sampling */
    icm_status_t init_status;    /**< result of the last init attempt */
    uint32_t     init_attempts;
    uint32_t     samples;        /**< good reads */
    uint32_t     bus_errors;
    uint32_t     nodata;
    uint32_t     late;           /**< loop period over 1.5 ms */
    uint32_t     id_errors;      /**< periodic WHO_AM_I check (every 100 ms) failed */
    uint32_t     lost;           /**< times sampling stopped and init started over */
    uint32_t     period_max_us;  /**< since last imu_reset_stats() */
    uint32_t     period_min_us;
    uint32_t     read_max_us;    /**< longest single burst read, including waiting for the bus */
} imu_stats_t;

/** Create the task (priority above the CAN and console tasks). It runs icm42688_init() itself and
 *  retries every second until it passes, so a missing IMU never blocks the rest of the firmware. */
void imu_task_start(void);

/** Latest good sample. @return false if there is none or it is older than IMU_STALE_US. */
bool imu_latest(icm_sample_t *out);

void imu_get_stats(imu_stats_t *out);
void imu_reset_stats(void);

#endif /* ELENA_IMU_TASK_H */

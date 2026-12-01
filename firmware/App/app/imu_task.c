/**
 * @file    imu_task.c
 * @brief   1 kHz IMU sampling, see imu_task.h.
 */
#include "imu_task.h"
#include "FreeRTOS.h"
#include "task.h"
#include "bsp_time.h"

#define PRIO_IMU      (tskIDLE_PRIORITY + 4)
#define STACK_IMU     384u
#define LATE_US       1500u
#define ID_CHECK_MS   100u     /* re-read WHO_AM_I this often: a dead or unplugged sensor still "reads" fine */

static icm_sample_t latest;
static bool         have_latest;
static imu_stats_t  st = { .period_min_us = UINT32_MAX };

static void publish(const icm_sample_t *s)
{
    taskENTER_CRITICAL();
    latest = *s;
    have_latest = true;
    taskEXIT_CRITICAL();
}

bool imu_latest(icm_sample_t *out)
{
    taskENTER_CRITICAL();
    const bool have = have_latest;
    *out = latest;
    taskEXIT_CRITICAL();
    return have && time_since_us(out->t_us) < IMU_STALE_US;
}

void imu_get_stats(imu_stats_t *out)
{
    taskENTER_CRITICAL();
    *out = st;
    taskEXIT_CRITICAL();
}

void imu_reset_stats(void)
{
    taskENTER_CRITICAL();
    st.samples = st.bus_errors = st.nodata = st.late = st.id_errors = st.lost = 0;
    st.period_max_us = st.read_max_us = 0;
    st.period_min_us = UINT32_MAX;
    taskEXIT_CRITICAL();
}

static void imu_task(void *arg)
{
    (void)arg;
    for (;;) {
        /* Bring-up: retry once a second until the sensor answers. */
        while (!st.ready) {
            const icm_status_t r = icm42688_init();
            taskENTER_CRITICAL();
            st.init_status = r;
            st.init_attempts++;
            st.ready = (r == ICM_OK);
            taskEXIT_CRITICAL();
            if (!st.ready) { vTaskDelay(pdMS_TO_TICKS(1000)); }
        }

        TickType_t last = xTaskGetTickCount();
        uint32_t   t_prev = time_us();
        unsigned   bad_in_row = 0;
        unsigned   id_check = 0;

        while (st.ready) {
            vTaskDelayUntil(&last, 1);
            const uint32_t t0 = time_us();
            const uint32_t period = t0 - t_prev;
            t_prev = t0;

            icm_sample_t s;
            const icm_status_t r = icm42688_read(&s);
            const uint32_t dt = time_since_us(t0);

            taskENTER_CRITICAL();
            if (period > st.period_max_us) { st.period_max_us = period; }
            if (period < st.period_min_us) { st.period_min_us = period; }
            if (period > LATE_US)          { st.late++; }
            if (dt > st.read_max_us)       { st.read_max_us = dt; }
            if (r == ICM_OK)               { st.samples++; }
            else if (r == ICM_ERR_NODATA)  { st.nodata++; }
            else                           { st.bus_errors++; }
            taskEXIT_CRITICAL();

            if (r == ICM_OK) {
                publish(&s);
                bad_in_row = 0;
            } else {
                ++bad_in_row;
            }
            if (++id_check >= ID_CHECK_MS) {
                id_check = 0;
                uint8_t id = 0;
                if (icm42688_who_am_i(&id) != ICM_OK || id != ICM42688_WHO_AM_I_VALUE) {
                    taskENTER_CRITICAL();
                    st.id_errors++;
                    taskEXIT_CRITICAL();
                    bad_in_row = 100u;              /* treat as lost */
                }
            }
            if (bad_in_row >= 100u) {
                /* 100 ms of failures, or the ID check failed: sensor reset or unplugged, start over. */
                taskENTER_CRITICAL();
                st.ready = false;
                st.lost++;
                taskEXIT_CRITICAL();
            }
        }
    }
}

void imu_task_start(void)
{
    BaseType_t ok = xTaskCreate(imu_task, "imu", STACK_IMU, NULL, PRIO_IMU, NULL);
    configASSERT(ok == pdPASS);
}

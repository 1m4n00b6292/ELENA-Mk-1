/**
 * @file    icm42688.c
 * @brief   ICM-42688-P driver, see icm42688.h. Register numbers from the TDK datasheet (DS-000347), bank 0.
 */
#include "icm42688.h"
#include "FreeRTOS.h"
#include "task.h"
#include "spi_bus.h"
#include "bsp_time.h"

/* Bank 0 registers */
#define REG_DEVICE_CONFIG   0x11u   /* bit 0 SOFT_RESET_CONFIG */
#define REG_TEMP_DATA1      0x1Du   /* first of 14 data bytes: TEMP(2) ACCEL XYZ(6) GYRO XYZ(6), big-endian */
#define REG_INT_STATUS      0x2Du
#define REG_PWR_MGMT0       0x4Eu   /* [3:2] GYRO_MODE, [1:0] ACCEL_MODE; 11 = low noise */
#define REG_GYRO_CONFIG0    0x4Fu   /* [7:5] GYRO_FS_SEL, [3:0] GYRO_ODR */
#define REG_ACCEL_CONFIG0   0x50u   /* [7:5] ACCEL_FS_SEL, [3:0] ACCEL_ODR */
#define REG_WHO_AM_I        0x75u
#define REG_BANK_SEL        0x76u

#define SPI_READ            0x80u
#define ODR_1KHZ            0x06u
#define PWR_LN_BOTH         0x0Fu
#define TIMEOUT             pdMS_TO_TICKS(5)

static icm_accel_fs_t cur_afs = ICM_ACCEL_4G;
static icm_gyro_fs_t  cur_gfs = ICM_GYRO_500DPS;

static icm_status_t wr(uint8_t reg, uint8_t val)
{
    return spi_bus_write(SPI_DEV_IMU, reg, &val, 1, TIMEOUT) == SPI_OK ? ICM_OK : ICM_ERR_BUS;
}

static icm_status_t rd(uint8_t reg, uint8_t *buf, size_t n)
{
    return spi_bus_read(SPI_DEV_IMU, (uint8_t)(reg | SPI_READ), buf, n, TIMEOUT) == SPI_OK ? ICM_OK : ICM_ERR_BUS;
}

static void wait_ms(uint32_t ms)
{
    if (xTaskGetSchedulerState() == taskSCHEDULER_RUNNING) {
        vTaskDelay(pdMS_TO_TICKS(ms) + 1u);
    } else {
        delay_us(ms * 1000u);
    }
}

icm_status_t icm42688_who_am_i(uint8_t *id)
{
    return rd(REG_WHO_AM_I, id, 1);
}

icm_status_t icm42688_set_fs(icm_accel_fs_t afs, icm_gyro_fs_t gfs)
{
    icm_status_t st = wr(REG_ACCEL_CONFIG0, (uint8_t)(((unsigned)afs << 5) | ODR_1KHZ));
    if (st == ICM_OK) { st = wr(REG_GYRO_CONFIG0, (uint8_t)(((unsigned)gfs << 5) | ODR_1KHZ)); }
    if (st == ICM_OK) { cur_afs = afs; cur_gfs = gfs; }
    return st;
}

icm_status_t icm42688_init(void)
{
    uint8_t id = 0;

    /* First access after power-up selects SPI; the result of this read is not trusted. */
    (void)icm42688_who_am_i(&id);
    if (wr(REG_BANK_SEL, 0) != ICM_OK)          { return ICM_ERR_BUS; }
    if (wr(REG_DEVICE_CONFIG, 0x01) != ICM_OK)  { return ICM_ERR_BUS; }   /* soft reset */
    wait_ms(2);                                                         /* datasheet: 1 ms */

    if (icm42688_who_am_i(&id) != ICM_OK)       { return ICM_ERR_BUS; }
    if (id != ICM42688_WHO_AM_I_VALUE)          { return ICM_ERR_ID; }

    if (icm42688_set_fs(ICM_ACCEL_4G, ICM_GYRO_500DPS) != ICM_OK) { return ICM_ERR_BUS; }
    if (wr(REG_PWR_MGMT0, PWR_LN_BOTH) != ICM_OK) { return ICM_ERR_BUS; }
    wait_ms(50);   /* gyro start-up 30 ms typ.; no register writes for 200 us after PWR_MGMT0 */

    icm_sample_t s;
    return icm42688_read(&s);
}

static inline int16_t be16(const uint8_t *p) { return (int16_t)(((uint16_t)p[0] << 8) | p[1]); }

icm_status_t icm42688_read(icm_sample_t *out)
{
    uint8_t b[14];
    if (rd(REG_TEMP_DATA1, b, sizeof(b)) != ICM_OK) { return ICM_ERR_BUS; }
    out->t_us   = time_us();
    out->temp   = be16(&b[0]);
    out->acc[0] = be16(&b[2]);
    out->acc[1] = be16(&b[4]);
    out->acc[2] = be16(&b[6]);
    out->gyr[0] = be16(&b[8]);
    out->gyr[1] = be16(&b[10]);
    out->gyr[2] = be16(&b[12]);
    /* -32768 is the sensor's "no valid data" marker (sensor off or still starting). */
    if (out->acc[2] == INT16_MIN && out->gyr[2] == INT16_MIN) { return ICM_ERR_NODATA; }
    return ICM_OK;
}

float icm42688_acc_lsb_per_g(void)
{
    return 32768.0f / (float)(16u >> (unsigned)cur_afs);          /* 16 g -> 2048, 4 g -> 8192 */
}

float icm42688_gyr_lsb_per_dps(void)
{
    static const float dps[] = { 2000.0f, 1000.0f, 500.0f, 250.0f, 125.0f };
    return 32768.0f / dps[cur_gfs];                                /* 500 dps -> 65.5 */
}

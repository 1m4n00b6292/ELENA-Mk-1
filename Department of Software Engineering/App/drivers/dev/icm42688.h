/**
 * @file    icm42688.h
 * @brief   L3: TDK ICM-42688-P 6-axis IMU on SPI3 / CS1 (via spi_bus, L2).
 *
 * Default setup (frame spec): accel ±4 g (8192 LSB/g), gyro ±500 dps (65.5 LSB/dps), both 1 kHz ODR,
 * low-noise mode. J4 has no interrupt line, so the caller polls at 1 kHz: one 14-byte burst read from
 * TEMP_DATA1 (0x1D) takes about 20 us at 6 MHz. Values come out raw (counts) and already converted
 * from the sensor's big-endian to native little-endian.
 *
 * Power the module from 3.3 V: the chip is rated 3.6 V max (see BENCH_TESTS.md, L2-1).
 */
#ifndef ELENA_ICM42688_H
#define ELENA_ICM42688_H

#include <stdbool.h>
#include <stdint.h>

#define ICM42688_WHO_AM_I_VALUE   0x47u

typedef enum { ICM_ACCEL_16G = 0, ICM_ACCEL_8G = 1, ICM_ACCEL_4G = 2, ICM_ACCEL_2G = 3 } icm_accel_fs_t;
typedef enum { ICM_GYRO_2000DPS = 0, ICM_GYRO_1000DPS = 1, ICM_GYRO_500DPS = 2, ICM_GYRO_250DPS = 3,
               ICM_GYRO_125DPS = 4 } icm_gyro_fs_t;

typedef struct {
    uint32_t t_us;      /**< time_us() right after the burst read */
    int16_t  temp;      /**< raw; deg C = temp / 132.48 + 25 */
    int16_t  acc[3];    /**< raw counts, X Y Z */
    int16_t  gyr[3];    /**< raw counts, X Y Z */
} icm_sample_t;

typedef enum {
    ICM_OK = 0,
    ICM_ERR_BUS,        /**< SPI transfer failed */
    ICM_ERR_ID,         /**< WHO_AM_I is not 0x47: wrong chip, not powered or not wired */
    ICM_ERR_NODATA,     /**< sensor still reports -32768 (data not ready / sensor off) */
} icm_status_t;

/** Soft reset, check WHO_AM_I, set ±4 g / ±500 dps at 1 kHz, low-noise mode. Blocks about 60 ms. */
icm_status_t icm42688_init(void);
/** Burst-read temperature, accel and gyro. */
icm_status_t icm42688_read(icm_sample_t *out);
/** Change full scale at run time (SET_PARAM later). Takes effect on the next sample. */
icm_status_t icm42688_set_fs(icm_accel_fs_t afs, icm_gyro_fs_t gfs);
/** Raw WHO_AM_I read, for the console. */
icm_status_t icm42688_who_am_i(uint8_t *id);

/** Scale factors for the current full scale (LSB per g, LSB per dps). */
float icm42688_acc_lsb_per_g(void);
float icm42688_gyr_lsb_per_dps(void);
static inline float icm42688_temp_c(int16_t raw) { return (float)raw / 132.48f + 25.0f; }

#endif /* ELENA_ICM42688_H */

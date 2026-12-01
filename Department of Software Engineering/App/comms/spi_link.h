/**
 * @file    spi_link.h
 * @brief   L4: SPI1 slave link to the Pi 5 (frame spec "SPI link").
 *
 * Per transaction: the H562 has a 64-byte response loaded and both DMAs armed, then raises DRDY (PC4).
 * The Pi asserts CE0 (NSS, PA4) and clocks 64 bytes. NSS falling drops DRDY (EXTI4). NSS rising wakes the
 * link task, which checks that exactly 64 bytes arrived, validates and handles the command, builds the next
 * response, re-arms DMA and raises DRDY again. A transfer of any other length is aborted, counted and
 * answered with ACK_RESULT 6 in the next telemetry.
 *
 * The link layer owns the frame format and the parameter commands (GET / SET / SAVE_PARAMS). Everything
 * about robot state (telemetry content, ARM, DRIVE, ESTOP, ...) is asked of the application through the
 * callbacks given to spi_link_start(), so this file holds no control policy.
 */
#ifndef ELENA_SPI_LINK_H
#define ELENA_SPI_LINK_H

#include <stdbool.h>
#include <stdint.h>
#include "spi_proto.h"

typedef struct {
    /** Fill everything except ack_seq / ack_result. Called in the link task, keep it short. */
    void     (*fill_telemetry)(sp_telemetry_t *t);
    /** DRIVE_TWIST, WHEEL_SPEED, WHEEL_DUTY, ARM, ESTOP, CLEAR_FAULTS (already validated). */
    sp_ack_t (*on_command)(const sp_cmd_t *c);
    /** SET_PARAM, SAVE_PARAMS and REBOOT are refused while this returns true. */
    bool     (*is_armed)(void);
} link_app_t;

typedef struct {
    uint32_t transfers;        /**< NSS rising edges seen */
    uint32_t frames_ok;        /**< valid frames handled */
    uint32_t short_xfers;      /**< not exactly 64 bytes (or SPI error) */
    uint32_t bad_crc, unknown_type, bad_len, bad_key, refused;
    uint32_t param_replies;
    uint32_t rearm_fails;
    uint32_t turnaround_max_us; /**< NSS rising to DRDY high, worst case */
    uint32_t turnaround_last_us;
    /* Turnaround broken down (worst case of each step, us): NSS rising -> link task running, waiting for the
     * SPI completion callback, parse + handle + build the response, re-arm DMA + DRDY */
    uint32_t t_wake_max, t_wait_max, t_build_max, t_arm_max;
    /* Snapshot taken at the last short transfer, before the abort (diagnosis) */
    uint32_t short_sr;          /**< SPI1->SR */
    uint32_t short_cr1;         /**< SPI1->CR1 (bit 0 SPE) */
    uint16_t short_rx_left;     /**< RX DMA bytes still to receive (64 = no byte arrived) */
    uint16_t short_tx_left;     /**< TX DMA bytes not yet moved into the SPI FIFO */
} spi_link_stats_t;

typedef struct {
    uint32_t t_ms;
    uint8_t  type, seq, len, ack;
} spi_link_log_t;

void spi_link_start(const link_app_t *app);
void spi_link_get_stats(spi_link_stats_t *out);
void spi_link_clear_stats(void);
/** Milliseconds since the last valid frame (any TYPE). UINT32_MAX if none yet. For HOST_TIMEOUT (L5). */
uint32_t spi_link_ms_since_valid(void);
/** Next entry of the 32-frame log, oldest first. @return false when there is nothing new. */
bool spi_link_log_next(spi_link_log_t *out, uint32_t *lost);
/** Copy of the last response frame sent (for the console `link raw`). */
void spi_link_last_tx(uint8_t out[SP_FRAME_LEN]);
void spi_link_last_rx(uint8_t out[SP_FRAME_LEN]);

/** Busy-sample PA4 (NSS), PA5 (SCK), PA7 (MOSI) and PA6 (MISO) for @p ms and count level changes.
 *  Undersamples a 4 MHz clock, but any count above 0 proves the pin toggles at the MCU. */
void spi_link_pin_probe(uint32_t ms, uint32_t edges[4]);

/* Called from hal_callbacks.c (SPI1 transfer complete / error) */
void spi_link_on_done(bool error);

#endif /* ELENA_SPI_LINK_H */

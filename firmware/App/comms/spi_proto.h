/**
 * @file    spi_proto.h
 * @brief   L4: Pi <-> H562 SPI frame format (frame spec, "SPI link"). Pure code, no HAL or RTOS, so
 *          tests/host runs it on a PC against the spec's examples.
 *
 * Every transaction is 64 bytes each way: SOF 0xA5, VER 0x01, TYPE, SEQ, LEN, FLAGS, 56-byte payload,
 * CRC-16/CCITT-FALSE over bytes 0..61 stored little-endian in bytes 62..63. All fields little-endian.
 */
#ifndef ELENA_SPI_PROTO_H
#define ELENA_SPI_PROTO_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define SP_FRAME_LEN        64u
#define SP_PAYLOAD_MAX      56u
#define SP_SOF              0xA5u
#define SP_VER              0x01u

/* Pi -> H562 */
#define SP_T_POLL           0x00u
#define SP_T_DRIVE_TWIST    0x01u
#define SP_T_WHEEL_SPEED    0x02u
#define SP_T_WHEEL_DUTY     0x03u
#define SP_T_ARM            0x10u
#define SP_T_ESTOP          0x11u
#define SP_T_CLEAR_FAULTS   0x12u
#define SP_T_SET_PARAM      0x20u
#define SP_T_GET_PARAM      0x21u
#define SP_T_SAVE_PARAMS    0x22u
#define SP_T_REBOOT         0x7Fu
/* H562 -> Pi */
#define SP_T_TELEMETRY      0x80u
#define SP_T_PARAM_REPLY    0x81u

#define SP_KEY_ARM          0x4D52u
#define SP_KEY_SAVE         0x5356u
#define SP_KEY_REBOOT       0x5242u

#define SP_FLAG_PARAM_WAIT  0x01u   /* response: (another) param reply is waiting */
#define SP_FLAG_FAULTS      0x02u   /* response: faults latched */

/* ACK_RESULT */
typedef enum {
    SP_ACK_OK = 0,
    SP_ACK_BAD_CRC = 1,             /* also bad SOF or VER: the frame cannot be trusted */
    SP_ACK_UNKNOWN_TYPE = 2,
    SP_ACK_BAD_LEN = 3,
    SP_ACK_REFUSED = 4,             /* not allowed in this state */
    SP_ACK_BAD_KEY = 5,
    SP_ACK_SHORT = 6,               /* transfer was not 64 bytes */
} sp_ack_t;

/* STATE */
enum { SP_ST_BOOT = 0, SP_ST_DISARMED = 1, SP_ST_ARMED = 2, SP_ST_ESTOP = 3, SP_ST_FAULT = 4 };

/* PARAM_REPLY status */
enum { SP_PS_OK = 0, SP_PS_UNKNOWN = 1, SP_PS_RANGE = 2, SP_PS_READONLY = 3, SP_PS_ARMED = 4 };

/** A decoded command. Only the members of its TYPE are valid. */
typedef struct {
    uint8_t type, seq, len, flags;
    union {
        struct { int16_t vx, vy, wz; uint16_t accel_max; } twist;
        struct { int16_t w[4]; } wheels;            /* WHEEL_SPEED (0.1 rpm) or WHEEL_DUTY (0.01 %) */
        struct { uint16_t key; uint8_t arm; } arm;
        struct { uint32_t mask; } clear;
        struct { uint16_t id; float value; } set_param;
        struct { uint16_t id; } get_param;
        struct { uint16_t key; } save;
        struct { uint16_t key; uint8_t target; } reboot;
    } u;
} sp_cmd_t;

/** Validate and decode a received frame. Checks SOF, VER, CRC, TYPE and LEN (exact per type), and
 *  the key of ARM / SAVE_PARAMS / REBOOT. @p out->seq is filled whenever the header is readable. */
sp_ack_t sp_parse_cmd(const uint8_t frame[SP_FRAME_LEN], sp_cmd_t *out);

/** TELEMETRY content (frame bytes 6..61). */
typedef struct {
    uint8_t  ack_seq, ack_result, state, drv_online;
    uint32_t faults;
    uint32_t time_us;
    int16_t  acc[3], gyr[3], imu_temp;
    int16_t  wheel_spd[4];      /* 0.1 rpm */
    int32_t  wheel_pos[4];      /* unwrapped encoder counts */
    uint8_t  motor_i[4];        /* 0.1 A, magnitude */
    uint16_t vbus;              /* 10 mV */
} sp_telemetry_t;

typedef struct {
    uint16_t id;
    uint8_t  status;
    float    value;
} sp_param_reply_t;

void sp_build_telemetry(uint8_t frame[SP_FRAME_LEN], uint8_t seq, uint8_t flags, const sp_telemetry_t *t);
void sp_build_param_reply(uint8_t frame[SP_FRAME_LEN], uint8_t seq, uint8_t flags, const sp_param_reply_t *r);

/** Helpers for test tools: build a command frame from a raw payload. */
void sp_build_frame(uint8_t frame[SP_FRAME_LEN], uint8_t type, uint8_t seq, uint8_t flags,
                    const uint8_t *payload, uint8_t len);

const char *sp_type_name(uint8_t type);
const char *sp_ack_name(uint8_t ack);

#endif /* ELENA_SPI_PROTO_H */

/**
 * @file    unidrive_proto.h
 * @brief   L3: UNIDRIVE V1 CAN frame packing and parsing (frame spec, section "CAN").
 *
 * Pure functions with no RTOS or HAL dependency, so tests/host builds and runs them on a PC.
 * All multi-byte fields are little-endian. Periodic frames end in CRC-8 SAE J1850 over bytes 0..6.
 */
#ifndef ELENA_UNIDRIVE_PROTO_H
#define ELENA_UNIDRIVE_PROTO_H

#include <stdbool.h>
#include <stdint.h>

#define UD_NODES            4u          /**< node ids 1..4: 1 FL, 2 FR, 3 RL, 4 RR */

/* CAN IDs (function code + node id) */
#define UD_ID_CONTROL       0x000u
#define UD_ID_FAULT_EVENT   0x080u
#define UD_ID_SPEED_CMD     0x200u
#define UD_ID_FEEDBACK      0x280u
#define UD_ID_STATUS        0x300u
#define UD_ID_PARAM_RESP    0x580u
#define UD_ID_PARAM_REQ     0x600u
#define UD_ID_BOOT          0x700u

/* CONTROL commands */
#define UD_CTL_ENABLE       0x01u
#define UD_CTL_DISABLE      0x02u
#define UD_CTL_ESTOP        0x80u
#define UD_CTL_CLEAR        0x81u

typedef enum { UD_MODE_COAST = 0, UD_MODE_BRAKE = 1, UD_MODE_SPEED = 2, UD_MODE_DUTY = 3 } ud_mode_t;

#define UD_FLAG_RESET_ENC   0x01u

typedef enum { UD_ST_INIT = 0, UD_ST_DISABLED = 1, UD_ST_ENABLED = 2, UD_ST_FAULT = 3, UD_ST_ESTOP = 4 } ud_state_t;

/* STATUS.FAULTS bits */
#define UD_F_OVERCURRENT    0x01u
#define UD_F_OVERTEMP       0x02u
#define UD_F_UNDERVOLT      0x04u
#define UD_F_OVERVOLT       0x08u
#define UD_F_CMD_TIMEOUT    0x10u
#define UD_F_ENCODER        0x20u
#define UD_F_BAD_CRC        0x40u
#define UD_F_INTERNAL       0x80u

/* PARAM ops */
#define UD_P_READ           0x01u
#define UD_P_WRITE          0x02u
#define UD_P_SAVE           0x03u
#define UD_P_REPLY          0x80u
#define UD_P_ERROR          0xFFu

#define UD_T_MOT_NONE       (-128)

typedef struct {
    int16_t   setpoint;     /**< 0.1 rpm (MODE 2) or 0.01 % duty (MODE 3) */
    ud_mode_t mode;
    uint8_t   counter;
    uint16_t  accel_max;    /**< rpm/s, 0 = driver default */
    uint8_t   flags;
} ud_speed_cmd_t;

typedef struct {
    int16_t speed;          /**< 0.1 rpm */
    int16_t current;        /**< 10 mA */
    int16_t enc;            /**< raw, wraps */
    uint8_t counter;        /**< echo of the accepted SPEED_CMD counter */
} ud_feedback_t;

typedef struct {
    uint8_t  state;         /**< ud_state_t */
    uint8_t  faults;        /**< UD_F_* */
    uint16_t vbus;          /**< 10 mV */
    int8_t   t_drv;         /**< deg C */
    int8_t   t_mot;         /**< deg C, UD_T_MOT_NONE = no sensor */
    uint8_t  counter;
} ud_status_t;

typedef struct {
    uint8_t  op;            /**< reply: request op | 0x80, or 0xFF */
    uint16_t index;
    union { float f; uint32_t u; } value;   /**< f32 value, or error code when op == 0xFF */
} ud_param_t;

typedef enum {
    UD_OK = 0,
    UD_ERR_DLC,             /**< wrong length */
    UD_ERR_CRC,             /**< CRC-8 mismatch */
    UD_ERR_ID,              /**< not a frame this parser handles */
} ud_result_t;

/* What a received ID is: function code (UD_ID_*) and node 1..4. */
typedef struct { uint16_t func; uint8_t node; } ud_id_t;
/** Split a received ID. @return false if node is not 1..4 or the function is not driver to H562. */
bool ud_decode_id(uint16_t id, ud_id_t *out);

/* Packers fill @p d (8 bytes) and return the DLC. */
uint8_t ud_pack_control(uint8_t cmd, uint8_t node, uint8_t d[8]);
uint8_t ud_pack_speed_cmd(const ud_speed_cmd_t *c, uint8_t d[8]);
uint8_t ud_pack_param(const ud_param_t *p, uint8_t d[8]);

ud_result_t ud_parse_feedback(const uint8_t *d, uint8_t dlc, ud_feedback_t *out);
ud_result_t ud_parse_status(const uint8_t *d, uint8_t dlc, ud_status_t *out);  /**< STATUS and FAULT_EVENT */
ud_result_t ud_parse_param(const uint8_t *d, uint8_t dlc, ud_param_t *out);
ud_result_t ud_parse_boot(const uint8_t *d, uint8_t dlc, uint32_t *version);   /**< 4 raw bytes, LE */

/**
 * Encoder unwrap: turns the driver's free-running i16 count into an i32 position.
 * Correct as long as the wheel moves less than 32767 counts between two feedback frames (10 ms).
 */
typedef struct {
    int32_t pos;
    int16_t last;
    bool    valid;
} ud_enc_t;

void    ud_enc_init(ud_enc_t *e);
/** Feed one raw sample. The first sample after init or rebase only sets the baseline. */
int32_t ud_enc_update(ud_enc_t *e, int16_t raw);
/** The driver's count jumps (reboot, or SPEED_CMD reset-encoder flag): keep pos, take the next raw as baseline. */
void    ud_enc_rebase(ud_enc_t *e);

const char *ud_state_name(uint8_t state);

#endif /* ELENA_UNIDRIVE_PROTO_H */

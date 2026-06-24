#ifndef PROTOCOL_H
#define PROTOCOL_H

#include "config.h"

/* ---- Detection (from YOLO or blob tracker) ---- */
typedef struct {
    uint8_t  valid;
    uint8_t  cls;
    uint16_t x, y, w, h;
    uint8_t  conf;
} Detection_t;

/* ---- Omnidirectional motion command ---- */
typedef struct {
    int16_t v_x;    /* forward */
    int16_t v_y;    /* lateral */
    int16_t v_z;    /* reserved (0) */
    int16_t rot;    /* rotation */
} MotionCmd_t;

/* ---- ESP32 status feedback ---- */
typedef struct {
    uint16_t bat_mv;
    uint8_t  err_code;
    uint8_t  track_state;
} StatusFrame_t;

/* ---- Config command types ---- */
typedef enum {
    CFG_KF_Q_POS = 0,
    CFG_KF_Q_VEL,
    CFG_KF_R_X,
    CFG_KF_R_Y,
    CFG_KF_RATIO_FAR,
    CFG_KF_RATIO_NEAR,
    CFG_PID_PROFILE,
    CFG_SERVO_X_CENTER,
    CFG_SERVO_Y_CENTER,
    CFG_TRACK_MODE,
    CFG_AREA_REF,
    CFG_HSV_H_MIN,
    CFG_HSV_H_MAX,
    CFG_HSV_S_MIN,
    CFG_HSV_S_MAX,
    CFG_HSV_V_MIN,
    CFG_HSV_V_MAX,
    CFG_SYS_RESET,
    CFG_COUNT
} ConfigParam_t;

/* ---- Tracking mode ---- */
typedef enum {
    MODE_AI      = 0,   /* YOLO via UART2 */
    MODE_ONBOARD = 1,   /* OV5640 DCMI blob tracker */
} TrackMode_t;

/* ---- Frame types ---- */
typedef enum {
    FRAME_NONE = 0,
    FRAME_T,       /* $T — YOLO detection */
    FRAME_N,       /* $N — no target heartbeat */
    FRAME_M,       /* $M — motion (legacy 3-field) */
    FRAME_O,       /* $O — motion (new 4-field) */
    FRAME_S,       /* $S — status feedback from ESP32 */
    FRAME_C,       /* $C — config command */
    FRAME_D,       /* $D — debug output */
    FRAME_E,       /* $E — error report */
} FrameType_t;

/* ---- Frame type byte ---- */
#define FRAME_CHAR_T  'T'
#define FRAME_CHAR_N  'N'
#define FRAME_CHAR_M  'M'
#define FRAME_CHAR_O  'O'
#define FRAME_CHAR_S  'S'
#define FRAME_CHAR_C  'C'
#define FRAME_CHAR_D  'D'
#define FRAME_CHAR_E  'E'

/* ---- State names ---- */
typedef enum {
    STATE_IDLE      = 0,
    STATE_TRACKING  = 1,
    STATE_APPROACH  = 2,
    STATE_IN_RANGE  = 3,
    STATE_RETREAT   = 4
} TrackState_t;

/* ---- Parsers ---- */
uint8_t     protocol_parse_frame(const uint8_t *buf, uint16_t len, Detection_t *det);
FrameType_t protocol_get_type(const uint8_t *buf, uint16_t len);
uint8_t     protocol_parse_status(const uint8_t *buf, uint16_t len, StatusFrame_t *s);
uint8_t     protocol_parse_config(const uint8_t *buf, uint16_t len,
                                   ConfigParam_t *param, float *val);

/* ---- Builders ---- */
uint8_t protocol_build_motion(char *buf, uint16_t buf_size,
                               int16_t v_x, int16_t v_y, int16_t v_z);
uint8_t protocol_build_omni(char *buf, uint16_t buf_size,
                              int16_t v_x, int16_t v_y, int16_t v_z, int16_t rot);
uint8_t protocol_build_status(char *buf, uint16_t buf_size,
                               uint16_t bat_mv, uint8_t err, uint8_t state);
uint8_t protocol_build_config_ack(char *buf, uint16_t buf_size,
                                   ConfigParam_t param, float val);
uint8_t protocol_build_error(char *buf, uint16_t buf_size, uint8_t code);
uint8_t protocol_build_debug(char *buf, uint16_t buf_size, const char *msg);

const char* state_name(TrackState_t s);
const char* mode_name(TrackMode_t m);

#endif

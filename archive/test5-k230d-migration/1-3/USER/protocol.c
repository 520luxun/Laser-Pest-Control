#include "protocol.h"
#include <stdlib.h>
#include <string.h>
#include <stdio.h>

uint8_t protocol_parse_frame(const uint8_t *buf, uint16_t len, Detection_t *det)
{
    det->valid = 0;
    if (len < 5 || buf[0] != '$') return 0;  /* '#' already stripped by caller */

    /* $N# = no target */
    if (buf[1] == 'N' && len == 3) return 0;

    /* $T,cls,x,y,w,h,conf# */
    if (buf[1] != 'T' || buf[2] != ',') return 0;

    const char *p = (const char*)buf + 3;
    char *end;
    det->cls  = (uint8_t)strtol(p, &end, 10);  p = end + 1;
    det->x    = (uint16_t)strtol(p, &end, 10); p = end + 1;
    det->y    = (uint16_t)strtol(p, &end, 10); p = end + 1;
    det->w    = (uint16_t)strtol(p, &end, 10); p = end + 1;
    det->h    = (uint16_t)strtol(p, &end, 10); p = end + 1;
    det->conf = (uint8_t)strtol(p, &end, 10);

    /* Validate ranges */
    if (det->x > IMG_WIDTH || det->y > IMG_HEIGHT) return 0;
    if (det->w == 0 || det->h == 0 ||
        det->w > IMG_WIDTH || det->h > IMG_HEIGHT) return 0;
    if (det->conf > 100) return 0;

    det->valid = 1;
    return 1;
}

uint8_t protocol_build_motion(char *buf, uint16_t buf_size,
                               int16_t v_x, int16_t v_y, int16_t v_z)
{
    int n = snprintf(buf, buf_size, "$M,%d,%d,%d#", v_x, v_y, v_z);
    return (n > 0 && n < (int)buf_size) ? 1 : 0;
}

const char* state_name(TrackState_t s)
{
    switch (s) {
        case STATE_IDLE:     return "IDLE";
        case STATE_TRACKING: return "TRACKING";
        case STATE_APPROACH: return "APPROACH";
        case STATE_IN_RANGE: return "IN_RANGE";
        case STATE_RETREAT:  return "RETREAT";
        default:             return "UNKNOWN";
    }
}

/* ====== New: Frame type detection ====== */
FrameType_t protocol_get_type(const uint8_t *buf, uint16_t len)
{
    if (len < 2 || buf[0] != '$') return FRAME_NONE;
    switch (buf[1]) {
        case 'T': return FRAME_T;
        case 'N': return FRAME_N;
        case 'M': return FRAME_M;
        case 'O': return FRAME_O;
        case 'S': return FRAME_S;
        case 'C': return FRAME_C;
        case 'D': return FRAME_D;
        case 'E': return FRAME_E;
        default:  return FRAME_NONE;
    }
}

/* ====== New: Parse $S,bat_mv,err_code,state# ====== */
uint8_t protocol_parse_status(const uint8_t *buf, uint16_t len,
                               StatusFrame_t *s)
{
    if (!buf || !s || len < 8) return 0;
    if (buf[0] != '$' || buf[1] != 'S') return 0;

    char tmp[32];
    uint16_t n = (len - 4) < 31 ? (len - 4) : 31;
    memcpy(tmp, (const char*)buf + 3, n);
    tmp[n] = '\0';

    char *tok = strtok(tmp, ",");
    if (!tok) return 0;
    s->bat_mv = (uint16_t)atoi(tok);

    tok = strtok(NULL, ",");
    if (!tok) return 0;
    s->err_code = (uint8_t)atoi(tok);

    tok = strtok(NULL, ",");
    if (!tok) return 0;
    s->track_state = (uint8_t)atoi(tok);

    return 1;
}

/* ====== New: Parse $C,cmd,param,val# ====== */
uint8_t protocol_parse_config(const uint8_t *buf, uint16_t len,
                               ConfigParam_t *param, float *val)
{
    if (!buf || !param || !val || len < 8) return 0;
    if (buf[0] != '$' || buf[1] != 'C') return 0;

    char tmp[64];
    uint16_t n = (len - 4) < 63 ? (len - 4) : 63;
    memcpy(tmp, (const char*)buf + 3, n);
    tmp[n] = '\0';

    char *cmd_str = strtok(tmp, ",");
    if (!cmd_str) return 0;

    char *param_str = strtok(NULL, ",");
    if (!param_str) return 0;

    char *val_str = strtok(NULL, ",");
    if (!val_str) return 0;

    *val = atof(val_str);

    /* Map string to ConfigParam_t */
    if      (strcmp(cmd_str, "kf") == 0 && strcmp(param_str, "q_pos") == 0)  *param = CFG_KF_Q_POS;
    else if (strcmp(cmd_str, "kf") == 0 && strcmp(param_str, "q_vel") == 0)  *param = CFG_KF_Q_VEL;
    else if (strcmp(cmd_str, "kf") == 0 && strcmp(param_str, "r_x") == 0)    *param = CFG_KF_R_X;
    else if (strcmp(cmd_str, "kf") == 0 && strcmp(param_str, "r_y") == 0)    *param = CFG_KF_R_Y;
    else if (strcmp(cmd_str, "kf") == 0 && strcmp(param_str, "ratio_far") == 0) *param = CFG_KF_RATIO_FAR;
    else if (strcmp(cmd_str, "kf") == 0 && strcmp(param_str, "ratio_near") == 0) *param = CFG_KF_RATIO_NEAR;
    else if (strcmp(cmd_str, "pid") == 0 && strcmp(param_str, "profile") == 0) *param = CFG_PID_PROFILE;
    else if (strcmp(cmd_str, "servo") == 0 && strcmp(param_str, "x_center") == 0) *param = CFG_SERVO_X_CENTER;
    else if (strcmp(cmd_str, "servo") == 0 && strcmp(param_str, "y_center") == 0) *param = CFG_SERVO_Y_CENTER;
    else if (strcmp(cmd_str, "track") == 0 && strcmp(param_str, "mode") == 0) *param = CFG_TRACK_MODE;
    else if (strcmp(cmd_str, "area") == 0 && strcmp(param_str, "ref") == 0) *param = CFG_AREA_REF;
    else if (strcmp(cmd_str, "hsv") == 0 && strcmp(param_str, "h_min") == 0) *param = CFG_HSV_H_MIN;
    else if (strcmp(cmd_str, "hsv") == 0 && strcmp(param_str, "h_max") == 0) *param = CFG_HSV_H_MAX;
    else if (strcmp(cmd_str, "hsv") == 0 && strcmp(param_str, "s_min") == 0) *param = CFG_HSV_S_MIN;
    else if (strcmp(cmd_str, "hsv") == 0 && strcmp(param_str, "s_max") == 0) *param = CFG_HSV_S_MAX;
    else if (strcmp(cmd_str, "hsv") == 0 && strcmp(param_str, "v_min") == 0) *param = CFG_HSV_V_MIN;
    else if (strcmp(cmd_str, "hsv") == 0 && strcmp(param_str, "v_max") == 0) *param = CFG_HSV_V_MAX;
    else if (strcmp(cmd_str, "sys") == 0 && strcmp(param_str, "reset") == 0) *param = CFG_SYS_RESET;
    else return 0;

    return 1;
}

/* ====== New: Build $O,v_x,v_y,v_z,rot# ====== */
uint8_t protocol_build_omni(char *buf, uint16_t buf_size,
                              int16_t v_x, int16_t v_y, int16_t v_z, int16_t rot)
{
    if (!buf || buf_size < 20) return 0;
    int n = snprintf(buf, buf_size, "$O,%d,%d,%d,%d#", v_x, v_y, v_z, rot);
    return (n > 0 && (uint16_t)n < buf_size) ? 1 : 0;
}

/* ====== New: Build $S,bat_mv,err,state# ====== */
uint8_t protocol_build_status(char *buf, uint16_t buf_size,
                               uint16_t bat_mv, uint8_t err, uint8_t state)
{
    if (!buf || buf_size < 20) return 0;
    int n = snprintf(buf, buf_size, "$S,%u,%u,%u#", bat_mv, err, state);
    return (n > 0 && (uint16_t)n < buf_size) ? 1 : 0;
}

/* ====== New: Build $C config ack ====== */
uint8_t protocol_build_config_ack(char *buf, uint16_t buf_size,
                                   ConfigParam_t param, float val)
{
    if (!buf || buf_size < 30) return 0;
    int n = snprintf(buf, buf_size, "$C,ack,%d,%.3f#", (int)param, val);
    return (n > 0 && (uint16_t)n < buf_size) ? 1 : 0;
}

/* ====== New: Build $E,code# ====== */
uint8_t protocol_build_error(char *buf, uint16_t buf_size, uint8_t code)
{
    if (!buf || buf_size < 10) return 0;
    int n = snprintf(buf, buf_size, "$E,%u#", code);
    return (n > 0 && (uint16_t)n < buf_size) ? 1 : 0;
}

/* ====== New: Build $D,msg# ====== */
uint8_t protocol_build_debug(char *buf, uint16_t buf_size, const char *msg)
{
    if (!buf || !msg || buf_size < 10) return 0;
    int n = snprintf(buf, buf_size, "$D,%s#", msg);
    return (n > 0 && (uint16_t)n < buf_size) ? 1 : 0;
}

/* ====== New: mode name helper ====== */
const char* mode_name(TrackMode_t m)
{
    switch (m) {
        case MODE_AI:      return "AI";
        case MODE_ONBOARD: return "ONBOARD";
        default:           return "?";
    }
}

#ifndef TRACKER_H
#define TRACKER_H

#include "config.h"
#include "kalman.h"
#include "pid.h"
#include "protocol.h"

typedef struct {
    Kalman2D_t    kf;
    PID_t         pid_x;
    PID_t         pid_y;
    TrackState_t  state;
    TrackState_t  last_sent_state;
    Detection_t   last_det;
    uint32_t      last_det_ms;
    uint32_t      last_motion_ms;
    int16_t       servo_x_us;
    int16_t       servo_y_us;
    uint8_t       frame_confirm_cnt;
    uint8_t       last_cls;
    float         area_ratio;

    /* v2.0 additions */
    TrackModeConfig_t mode;
    uint32_t          mode_fail_ms;
    uint8_t           pid_profile;
    float             ref_area;
    float             ratio_far;
    float             ratio_near;

    /* v2.1: state anti-flicker & motion smoothing */
    uint8_t           state_confirm_cnt;
    TrackState_t      pending_state;
    int16_t           vx_history[3];
    uint8_t           vx_history_idx;
} Tracker_t;

void tracker_init(Tracker_t *t);
void tracker_set_mode(Tracker_t *t, TrackModeConfig_t mode);
void tracker_set_pid_profile(Tracker_t *t, uint8_t profile);
void tracker_update(Tracker_t *t, const Detection_t *det, uint32_t now_ms,
                    char *motion_buf, uint16_t buf_size);
void tracker_emergency_stop(Tracker_t *t, char *motion_buf, uint16_t buf_size);

#endif

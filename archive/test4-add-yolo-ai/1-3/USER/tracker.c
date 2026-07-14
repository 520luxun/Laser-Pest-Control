#include "tracker.h"
#include "servo.h"
#include "uart_bridge.h"

/* PID profile table [3 profiles][6 params] */
static const float pid_profiles[3][6] = {
    {  0.4f, 0.01f, 0.15f, 0.3f, 0.005f, 0.1f  },
    {  0.8f, 0.02f, 0.30f, 0.6f, 0.01f,  0.2f  },
    {  1.2f, 0.03f, 0.40f, 0.9f, 0.02f,  0.3f  },
};

void tracker_init(Tracker_t *t)
{
    kf_init(&t->kf);
    uint8_t p = 1;
    pid_init(&t->pid_x, pid_profiles[p][0], pid_profiles[p][1], pid_profiles[p][2],
             PID_X_IMAX, PID_X_IMIN, PID_DEADBAND_PX);
    pid_init(&t->pid_y, pid_profiles[p][3], pid_profiles[p][4], pid_profiles[p][5],
             PID_Y_IMAX, PID_Y_IMIN, PID_DEADBAND_PX);
    t->pid_profile = p;
    t->state             = STATE_IDLE;
    t->last_sent_state   = STATE_IDLE;
    t->last_det_ms       = 0;
    t->last_motion_ms    = 0;
    t->servo_x_us        = SERVO_CENTER_US;
    t->servo_y_us        = SERVO_CENTER_US;
    t->frame_confirm_cnt = 0;
    t->last_cls          = 0xFF;
    t->area_ratio        = 1.0f;
    t->mode              = TRACK_MODE_AI;
    t->mode_fail_ms      = 0;
    t->ref_area          = REF_AREA;
    t->ratio_far         = AREA_RATIO_FAR;
    t->ratio_near        = AREA_RATIO_NEAR;
    servo_center();
}

void tracker_set_mode(Tracker_t *t, TrackModeConfig_t mode)
{
    t->mode = mode;
    t->mode_fail_ms = 0;
    t->frame_confirm_cnt = 0;
    kf_reset(&t->kf);
}

void tracker_set_pid_profile(Tracker_t *t, uint8_t profile)
{
    if (profile > 2) return;
    pid_set_gains(&t->pid_x, pid_profiles[profile][0],
                  pid_profiles[profile][1], pid_profiles[profile][2]);
    pid_set_gains(&t->pid_y, pid_profiles[profile][3],
                  pid_profiles[profile][4], pid_profiles[profile][5]);
    t->pid_profile = profile;
}

void tracker_emergency_stop(Tracker_t *t, char *motion_buf, uint16_t buf_size)
{
    tracker_init(t);
    protocol_build_omni(motion_buf, buf_size, 0, 0, 0, 0);
    uart1_send_string(motion_buf);
}

static void build_coop_command(char *buf, uint16_t buf_size,
                                TrackState_t state, int16_t dx)
{
    int16_t vx = 0;
    (void)dx;  /* unused — future: rotation/lateral */
    /* Only send meaningful states (skip IDLE/TRACKING transient) */
    switch (state) {
    case STATE_IN_RANGE:   vx = 0;                break;
    case STATE_APPROACH:   vx =  FORWARD_SPEED;   break;
    case STATE_RETREAT:    vx = -RETREAT_SPEED;   break;
    default: buf[0] = '\0'; return;  /* skip IDLE, TRACKING */
    }
    protocol_build_omni(buf, buf_size, vx, 0, 0, 0);
}

void tracker_update(Tracker_t *t, const Detection_t *det, uint32_t now_ms,
                    char *motion_buf, uint16_t buf_size)
{
    float area, ratio;
    int16_t dx_raw;

    if (!det->valid) {
        /* Auto-fallback AI→ONBOARD disabled (OV5640 not connected yet) */
        if (t->state != STATE_IDLE &&
            (now_ms - t->last_det_ms) > TARGET_TIMEOUT_MS) {
            t->state = STATE_IDLE;
            t->frame_confirm_cnt = 0;
            kf_reset(&t->kf);
            pid_reset(&t->pid_x);
            pid_reset(&t->pid_y);
            servo_center();
            LED_OFF();
            protocol_build_omni(motion_buf, buf_size, 0, 0, 0, 0);
        } else {
            motion_buf[0] = '\0';  /* no command, not a timeout */
        }
        return;
    }
    if (det->cls != t->last_cls) {
        t->frame_confirm_cnt = 0;
        t->last_cls = det->cls;
    }
    if (!t->kf.ready) {
        t->frame_confirm_cnt++;
        if (t->frame_confirm_cnt < KF_INIT_FRAMES) {
            t->last_det_ms = now_ms;
            memcpy(&t->last_det, det, sizeof(Detection_t));
            return;
        }
    }

    kf_predict(&t->kf, KF_DT);
    kf_update(&t->kf, (float)det->x, (float)det->y);
    float kx = kf_get_x(&t->kf);
    float ky = kf_get_y(&t->kf);

    float out_x = pid_calc(&t->pid_x, kx - IMG_CENTER_X);
    float out_y = pid_calc(&t->pid_y, IMG_CENTER_Y - ky);  /* invert Y */
    t->servo_x_us = (int16_t)(SERVO_CENTER_US + out_x);
    t->servo_y_us = (int16_t)(SERVO_CENTER_US + out_y);
    servo_set_x(t->servo_x_us);
    servo_set_y(t->servo_y_us);
    /* Y-axis debug: toggle LED if Y output significant */
    if (out_y > 20.0f || out_y < -20.0f) LED_TOG();

    float *P = t->kf.p;
    if (P[0] > 5000.0f || P[5] > 5000.0f) {
        kf_reset(&t->kf);
        t->frame_confirm_cnt = 0;
    }

    area  = (float)(det->w * det->h);
    ratio = area / t->ref_area;
    t->area_ratio = ratio;

    switch (t->state) {
    case STATE_IDLE:     t->state = STATE_TRACKING; LED_ON(); break;
    case STATE_TRACKING:
        if (ratio < t->ratio_far)      t->state = STATE_APPROACH;
        else if (ratio > t->ratio_near) t->state = STATE_RETREAT;
        else                           t->state = STATE_IN_RANGE;
        break;
    case STATE_APPROACH:
        if (ratio > (t->ratio_far + AREA_HYST_DOWN)) t->state = STATE_IN_RANGE;
        break;
    case STATE_IN_RANGE:
        if (ratio < (t->ratio_far - AREA_HYST_DOWN))  t->state = STATE_APPROACH;
        else if (ratio > (t->ratio_near + AREA_HYST_DOWN)) t->state = STATE_RETREAT;
        break;
    case STATE_RETREAT:
        if (ratio < (t->ratio_near - AREA_HYST_DOWN)) t->state = STATE_IN_RANGE;
        break;
    }

    dx_raw = (int16_t)(kx - IMG_CENTER_X);
    /* Send immediately on state change, or at 2Hz for same state */
    if (t->state != t->last_sent_state ||
        (now_ms - t->last_motion_ms) >= 500) {
        build_coop_command(motion_buf, buf_size, t->state, dx_raw);
        t->last_sent_state = t->state;
        t->last_motion_ms = now_ms;
    } else {
        motion_buf[0] = '\0';
    }

    memcpy(&t->last_det, det, sizeof(Detection_t));
    t->last_det_ms = now_ms;
}

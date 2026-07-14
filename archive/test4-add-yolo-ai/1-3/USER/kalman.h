#ifndef KALMAN_H
#define KALMAN_H

#include "config.h"

typedef struct {
    float x[4];           /* State: [x, y, vx, vy] */
    float p[16];          /* Covariance: 4x4 flat */
    uint8_t ready;        /* Initialized flag */
    uint8_t init_cnt;     /* Confirmation counter */
    float q_pos;          /* Process noise: position (runtime-tunable) */
    float q_vel;          /* Process noise: velocity (runtime-tunable) */
    float r_x;            /* Measurement noise: X (runtime-tunable) */
    float r_y;            /* Measurement noise: Y (runtime-tunable) */
} Kalman2D_t;

void kf_init(Kalman2D_t *kf);
void kf_predict(Kalman2D_t *kf, float dt);
void kf_update(Kalman2D_t *kf, float mx, float my);
void kf_reset(Kalman2D_t *kf);
float kf_get_x(const Kalman2D_t *kf);
float kf_get_y(const Kalman2D_t *kf);
float kf_get_vx(const Kalman2D_t *kf);
float kf_get_vy(const Kalman2D_t *kf);
void kf_set_q_pos(Kalman2D_t *kf, float val);
void kf_set_q_vel(Kalman2D_t *kf, float val);
void kf_set_r(Kalman2D_t *kf, float r_x, float r_y);

#endif

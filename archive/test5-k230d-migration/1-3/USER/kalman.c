#include "kalman.h"
#include <string.h>

static void mat_mul_4x4_4x4(const float a[16], const float b[16], float c[16])
{
    for (int i = 0; i < 4; i++) {
        for (int j = 0; j < 4; j++) {
            c[i * 4 + j] = a[i * 4 + 0] * b[0 * 4 + j]
                         + a[i * 4 + 1] * b[1 * 4 + j]
                         + a[i * 4 + 2] * b[2 * 4 + j]
                         + a[i * 4 + 3] * b[3 * 4 + j];
        }
    }
}

void kf_init(Kalman2D_t *kf)
{
    memset(kf, 0, sizeof(Kalman2D_t));
    kf->p[0]  = 100.0f;
    kf->p[5]  = 100.0f;
    kf->p[10] = 50.0f;
    kf->p[15] = 50.0f;
    kf->q_pos = KF_Q_POS;
    kf->q_vel = KF_Q_VEL;
    kf->r_x   = KF_R_X;
    kf->r_y   = KF_R_Y;
}

void kf_predict(Kalman2D_t *kf, float dt)
{
    float x_new[4];
    x_new[0] = kf->x[0] + kf->x[2] * dt;
    x_new[1] = kf->x[1] + kf->x[3] * dt;
    x_new[2] = kf->x[2];
    x_new[3] = kf->x[3];

    kf->x[0] = x_new[0]; kf->x[1] = x_new[1];
    kf->x[2] = x_new[2]; kf->x[3] = x_new[3];

    /* A = state transition; A^T = its transpose */
    float a[16]  = { 1,0,dt,0, 0,1,0,dt, 0,0,1,0, 0,0,0,1 };
    float at[16] = { 1,0,0,0, 0,1,0,0, dt,0,1,0, 0,dt,0,1 };
    float q[16] = {0};
    q[0] = kf->q_pos; q[5] = kf->q_pos; q[10] = kf->q_vel; q[15] = kf->q_vel;

    float p_at[16], tmp[16];
    mat_mul_4x4_4x4(kf->p, at, tmp);   /* tmp = P * A^T */
    mat_mul_4x4_4x4(a, tmp, p_at);      /* p_at = A * P * A^T */
    for (int i = 0; i < 16; i++) kf->p[i] = p_at[i] + q[i];
}

void kf_update(Kalman2D_t *kf, float mx, float my)
{
    if (!kf->ready) {
        kf->x[0] = mx; kf->x[1] = my;
        kf->x[2] = 0;  kf->x[3] = 0;
        kf->ready = 1;
        return;
    }

    float y0 = mx - kf->x[0];
    float y1 = my - kf->x[1];

    float s00 = kf->p[0] + kf->r_x;
    float s01 = kf->p[1];
    float s10 = kf->p[4];
    float s11 = kf->p[5] + kf->r_y;

    float det = s00 * s11 - s01 * s10;
    if (det < 0.0001f) det = 0.0001f;

    float inv_s00 =  s11 / det;
    float inv_s01 = -s01 / det;
    float inv_s10 = -s10 / det;
    float inv_s11 =  s00 / det;

    float k00 = kf->p[0] * inv_s00 + kf->p[1] * inv_s10;
    float k01 = kf->p[0] * inv_s01 + kf->p[1] * inv_s11;
    float k10 = kf->p[4] * inv_s00 + kf->p[5] * inv_s10;
    float k11 = kf->p[4] * inv_s01 + kf->p[5] * inv_s11;
    float k20 = kf->p[8] * inv_s00 + kf->p[9] * inv_s10;
    float k21 = kf->p[8] * inv_s01 + kf->p[9] * inv_s11;
    float k30 = kf->p[12] * inv_s00 + kf->p[13] * inv_s10;
    float k31 = kf->p[12] * inv_s01 + kf->p[13] * inv_s11;

    kf->x[0] += k00 * y0 + k01 * y1;
    kf->x[1] += k10 * y0 + k11 * y1;
    kf->x[2] += k20 * y0 + k21 * y1;
    kf->x[3] += k30 * y0 + k31 * y1;

    float ikh[16] = {
        1 - k00, -k01, 0, 0,
        -k10, 1 - k11, 0, 0,
        -k20, -k21, 1, 0,
        -k30, -k31, 0, 1
    };
    float tmp[16];
    mat_mul_4x4_4x4(ikh, kf->p, tmp);
    for (int i = 0; i < 16; i++) kf->p[i] = tmp[i];
}

void kf_reset(Kalman2D_t *kf) { kf_init(kf); }
float kf_get_x(const Kalman2D_t *kf)  { return kf->x[0]; }
float kf_get_y(const Kalman2D_t *kf)  { return kf->x[1]; }
float kf_get_vx(const Kalman2D_t *kf) { return kf->x[2]; }
float kf_get_vy(const Kalman2D_t *kf) { return kf->x[3]; }

void kf_set_q_pos(Kalman2D_t *kf, float val)
{
    if (val > 0.0f) kf->q_pos = val;
}

void kf_set_q_vel(Kalman2D_t *kf, float val)
{
    if (val > 0.0f) kf->q_vel = val;
}

void kf_set_r(Kalman2D_t *kf, float r_x, float r_y)
{
    if (r_x > 0.0f) kf->r_x = r_x;
    if (r_y > 0.0f) kf->r_y = r_y;
}

#ifndef PID_H
#define PID_H

#include "config.h"

typedef struct {
    float kp, ki, kd;
    float integral;
    float error_prev;
    float imax, imin;
    float deadband;
    float output;
} PID_t;

void pid_init(PID_t *pid, float kp, float ki, float kd,
              float imax, float imin, float deadband);
float pid_calc(PID_t *pid, float error);
void pid_reset(PID_t *pid);
void pid_set_gains(PID_t *pid, float kp, float ki, float kd);

#endif

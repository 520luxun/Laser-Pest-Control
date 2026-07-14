#include "pid.h"

void pid_init(PID_t *pid, float kp, float ki, float kd,
              float imax, float imin, float deadband)
{
    pid->kp         = kp;
    pid->ki         = ki;
    pid->kd         = kd;
    pid->imax       = imax;
    pid->imin       = imin;
    pid->deadband   = deadband;
    pid->integral   = 0.0f;
    pid->error_prev = 0.0f;
    pid->output     = 0.0f;
}

float pid_calc(PID_t *pid, float error)
{
    /* Deadband */
    if (error > -pid->deadband && error < pid->deadband) {
        error = 0.0f;
    }

    /* Proportional */
    float p_term = pid->kp * error;

    /* Integral with anti-windup */
    pid->integral += error;
    if (pid->integral > pid->imax) pid->integral = pid->imax;
    if (pid->integral < pid->imin) pid->integral = pid->imin;
    float i_term = pid->ki * pid->integral;

    /* Derivative */
    float d_term = pid->kd * (error - pid->error_prev);
    pid->error_prev = error;

    /* Zero-crossing: halve integral to reduce overshoot */
    if ((error > 0 && pid->error_prev < 0) || (error < 0 && pid->error_prev > 0)) {
        pid->integral *= 0.5f;
    }

    pid->output = p_term + i_term + d_term;
    return pid->output;
}

void pid_reset(PID_t *pid)
{
    pid->integral   = 0.0f;
    pid->error_prev = 0.0f;
    pid->output     = 0.0f;
}

void pid_set_gains(PID_t *pid, float kp, float ki, float kd)
{
    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;
}

#include "app_chassis.h"
#include "app_motor.h"
#include "bsp_motor_iic.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

/* Current motion command (set by UART task, consumed by control task) */
static MotionCmd_t g_current_cmd = {0};
static portMUX_TYPE g_cmd_lock = portMUX_INITIALIZER_UNLOCKED;

/* Deadband: ignore tiny commands to prevent motor whine */
#define CMD_DEADBAND  20

void chassis_set_command(MotionCmd_t cmd)
{
    portENTER_CRITICAL(&g_cmd_lock);
    g_current_cmd = cmd;
    portEXIT_CRITICAL(&g_cmd_lock);
}

/*
 * Mecanum wheel kinematics.
 *
 * Wheel layout (top-down view, +x forward, +y right, +z CW rotation):
 *
 *   M1 (left-front)        M2 (right-front)
 *       ╲                      ╱
 *        ╲                    ╱
 *   ──────╲──────────────────╱──────
 *          ╲                ╱
 *   M3 (left-rear)    M4 (right-rear)
 *
 * v_M1 =  v_x - v_y - rot * CAR_APB
 * v_M2 =  v_x + v_y + rot * CAR_APB
 * v_M3 =  v_x + v_y - rot * CAR_APB
 * v_M4 =  v_x - v_y + rot * CAR_APB
 */
static inline int16_t clamp_speed(int s)
{
    if (s >  1000) return  1000;
    if (s < -1000) return -1000;
    return (int16_t)s;
}

void chassis_tick(void)
{
    MotionCmd_t cmd;
    portENTER_CRITICAL(&g_cmd_lock);
    cmd = g_current_cmd;
    portEXIT_CRITICAL(&g_cmd_lock);

    if (!cmd.valid) {
        motion_car_control(0, 0, 0);
        return;
    }

    /* Use original motor control — proven to work */
    motion_car_control(cmd.v_x, cmd.v_y, cmd.v_z);
}

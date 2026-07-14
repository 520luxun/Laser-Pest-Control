#include "app_motor.h"
#include "bsp_motor_iic.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static int speed_L1 = 0, speed_L2 = 0, speed_R1 = 0, speed_R2 = 0;

static float motion_get_apb(void)
{
    return CAR_APB;
}

void set_motor_config(int motor_type)
{
    if (motor_type == 1) {
        set_motor_type(1);
        vTaskDelay(pdMS_TO_TICKS(100));
        set_pluse_phase(30);
        vTaskDelay(pdMS_TO_TICKS(100));
        set_pluse_line(11);
        vTaskDelay(pdMS_TO_TICKS(100));
        set_wheel_dis(67.00f);
        vTaskDelay(pdMS_TO_TICKS(100));
        set_motor_deadzone(1600);
        vTaskDelay(pdMS_TO_TICKS(100));
    } else if (motor_type == 2) {
        set_motor_type(2);
        vTaskDelay(pdMS_TO_TICKS(100));
        set_pluse_phase(20);
        vTaskDelay(pdMS_TO_TICKS(100));
        set_pluse_line(13);
        vTaskDelay(pdMS_TO_TICKS(100));
        set_wheel_dis(48.00f);
        vTaskDelay(pdMS_TO_TICKS(100));
        set_motor_deadzone(1900);
        vTaskDelay(pdMS_TO_TICKS(100));
    } else if (motor_type == 3) {
        set_motor_type(3);
        vTaskDelay(pdMS_TO_TICKS(100));
        set_pluse_phase(45);
        vTaskDelay(pdMS_TO_TICKS(100));
        set_pluse_line(13);
        vTaskDelay(pdMS_TO_TICKS(100));
        set_wheel_dis(68.00f);
        vTaskDelay(pdMS_TO_TICKS(100));
        set_motor_deadzone(1250);
        vTaskDelay(pdMS_TO_TICKS(100));
    } else if (motor_type == 4) {
        set_motor_type(4);
        vTaskDelay(pdMS_TO_TICKS(100));
        set_pluse_phase(48);
        vTaskDelay(pdMS_TO_TICKS(100));
        set_motor_deadzone(1000);
        vTaskDelay(pdMS_TO_TICKS(100));
    } else if (motor_type == 5) {
        set_motor_type(1);
        vTaskDelay(pdMS_TO_TICKS(100));
        set_pluse_phase(40);
        vTaskDelay(pdMS_TO_TICKS(100));
        set_pluse_line(11);
        vTaskDelay(pdMS_TO_TICKS(100));
        set_wheel_dis(67.00f);
        vTaskDelay(pdMS_TO_TICKS(100));
        set_motor_deadzone(1600);
        vTaskDelay(pdMS_TO_TICKS(100));
    }

    ESP_LOGI(TAG, "Motor config done: type=%d", motor_type);
}

/*
 * Mecanum wheel kinematics.
 *
 * Wheel layout (top-down, +x forward, +y right, +z CW rotation):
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
void motion_car_control(int16_t v_x, int16_t v_y, int16_t v_z)
{
    if (v_x == 0 && v_y == 0 && v_z == 0) {
        control_speed(0, 0, 0, 0);
        control_pwm(0, 0, 0, 0);
        return;
    }

    float apb = motion_get_apb();
    float rot = ((float)v_z / 1000.0f) * apb;

    /* True mecanum — each wheel gets an independent speed */
    speed_L1 = (int)((float)v_x - (float)v_y - rot);  /* LF */
    speed_L2 = (int)((float)v_x + (float)v_y + rot);  /* RF */
    speed_R1 = (int)((float)v_x + (float)v_y - rot);  /* LR */
    speed_R2 = (int)((float)v_x - (float)v_y + rot);  /* RR */

    /* Clamp to motor PWM range */
    if (speed_L1 >  1000) speed_L1 =  1000;
    if (speed_L1 < -1000) speed_L1 = -1000;
    if (speed_L2 >  1000) speed_L2 =  1000;
    if (speed_L2 < -1000) speed_L2 = -1000;
    if (speed_R1 >  1000) speed_R1 =  1000;
    if (speed_R1 < -1000) speed_R1 = -1000;
    if (speed_R2 >  1000) speed_R2 =  1000;
    if (speed_R2 < -1000) speed_R2 = -1000;

    control_speed((int16_t)speed_L1, (int16_t)speed_L2,
                  (int16_t)speed_R1, (int16_t)speed_R2);
    control_pwm((int16_t)speed_L1, (int16_t)speed_L2,
                (int16_t)speed_R1, (int16_t)speed_R2);
}

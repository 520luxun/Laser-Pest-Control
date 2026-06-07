#include "app_motor.h"
#include "bsp_motor_iic.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static float speed_fb = 0;
static float speed_spin = 0;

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

void motion_car_control(int16_t v_x, int16_t v_y, int16_t v_z)
{
    float robot_apb = motion_get_apb();

    speed_fb   = (float)v_x;
    speed_spin = (v_z / 1000.0f) * robot_apb;

    if (v_x == 0 && v_y == 0 && v_z == 0) {
        control_speed(0, 0, 0, 0);
        return;
    }

    /* M1=rear-left, M2=front-left, M3=rear-right, M4=front-right.
     * Front motors (M2,M4) are physically reversed → INV_M2=INV_M4=1 in bsp_config.h */
    int rear_L  = (int)(speed_fb + speed_spin);
    int front_L = (int)(speed_fb + speed_spin);
    int rear_R  = (int)(speed_fb - speed_spin);
    int front_R = (int)(speed_fb - speed_spin);

    if (rear_L  >  1000) rear_L  =  1000;
    if (rear_L  < -1000) rear_L  = -1000;
    if (front_L >  1000) front_L =  1000;
    if (front_L < -1000) front_L = -1000;
    if (rear_R  >  1000) rear_R  =  1000;
    if (rear_R  < -1000) rear_R  = -1000;
    if (front_R >  1000) front_R =  1000;
    if (front_R < -1000) front_R = -1000;

    control_speed((int16_t)rear_L, (int16_t)front_L,
                  (int16_t)rear_R, (int16_t)front_R);
}

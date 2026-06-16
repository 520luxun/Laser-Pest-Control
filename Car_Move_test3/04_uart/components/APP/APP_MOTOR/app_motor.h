#ifndef APP_MOTOR_H
#define APP_MOTOR_H

#include "bsp_config.h"

/* Half the sum of wheelbase distances = (228+148)/2 mm */
#define CAR_APB   (188.0f)

void set_motor_config(int motor_type);
void motion_car_control(int16_t v_x, int16_t v_y, int16_t v_z);

#endif /* APP_MOTOR_H */

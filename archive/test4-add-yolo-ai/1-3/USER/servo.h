#ifndef SERVO_H
#define SERVO_H

#include "config.h"

void servo_init(void);
void servo_set_x(int16_t pulse_us);   /* 500-2500us */
void servo_set_y(int16_t pulse_us);
void servo_center(void);
void servo_set_center_x(int16_t pulse_us);
void servo_set_center_y(int16_t pulse_us);

#endif

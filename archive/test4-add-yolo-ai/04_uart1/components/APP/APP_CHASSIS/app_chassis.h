#ifndef APP_CHASSIS_H
#define APP_CHASSIS_H

#include "bsp_config.h"
#include "app_tracking.h"

void chassis_set_command(MotionCmd_t cmd);
void chassis_tick(void);

#endif

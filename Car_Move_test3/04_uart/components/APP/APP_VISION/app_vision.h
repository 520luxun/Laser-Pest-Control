#ifndef APP_VISION_H
#define APP_VISION_H

#include "bsp_config.h"

/**
 * @brief  Jetson UART frame receiver task (priority 9, ~50 Hz).
 * @details Reads binary motion frames from Jetson on UART2.
 *          Frame protocol: AA BB 05 04 [vx_H vx_L vz_H vz_L] CKSUM FF
 *          - vx  = forward/backward speed, range [-1000, 1000]
 *          - vz  = rotation speed, range [-2000, 2000]
 *          Calls motion_car_control(vx, 0, vz) to drive motors.
 *          Auto-stops the car if no frame arrives within VISION_AUTOSTOP_MS.
 *
 *          Only drives motors when g_mode == MODE_VISION.
 *          This task is started unconditionally at boot; it idles on UART
 *          timeout when not in vision mode.
 */
void jetson_uart_task(void *arg);

#endif /* APP_VISION_H */

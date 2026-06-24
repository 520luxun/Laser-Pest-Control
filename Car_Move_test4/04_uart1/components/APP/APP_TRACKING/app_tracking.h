#ifndef APP_TRACKING_H
#define APP_TRACKING_H

#include "bsp_config.h"

extern volatile uint8_t g_track_mode;

typedef struct {
    int16_t v_x, v_y, v_z;   /* v_z now = rotation for $O, was yaw */
    uint8_t valid;
} MotionCmd_t;

void app_tracking_init(void);
MotionCmd_t app_tracking_parse(const uint8_t *data, uint16_t len);

#endif

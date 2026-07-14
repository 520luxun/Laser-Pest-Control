/**
 * @file        app_ir_remote.h
 * @brief       IR remote control application layer
 * @details     Maps NEC remote commands to car motion control.
 *              Default button mapping (adjust NEC_CMD_* in bsp_ir_remote.h):
 *                UP/DOWN    -> forward/backward
 *                LEFT/RIGHT -> turn left/right
 *                OK         -> stop
 *                *#         -> speed up/down
 */

#ifndef APP_IR_REMOTE_H
#define APP_IR_REMOTE_H

#include "bsp_config.h"

#ifdef __cplusplus
extern "C" {
#endif

/* -------- Car movement commands -------- */
typedef enum {
    CAR_CMD_STOP = 0,
    CAR_CMD_FORWARD,
    CAR_CMD_BACKWARD,
    CAR_CMD_LEFT,
    CAR_CMD_RIGHT,
    CAR_CMD_SPEED_UP,
    CAR_CMD_SPEED_DOWN,
    CAR_CMD_NONE = 0xFF
} car_cmd_t;

/* -------- Remote control context -------- */
typedef struct {
    int16_t  base_speed;     /* Current forward speed (100-600) */
    int16_t  current_x;      /* Current v_x (forward/backward) */
    int16_t  current_z;      /* Current v_z (steering) */
    uint32_t last_cmd_ms;    /* Timestamp of last command */
    bool     active;         /* true when being remote-controlled */
} ir_remote_ctx_t;

/* -------- Public API -------- */

/**
 * @brief   Initialize IR remote control subsystem.
 */
void app_ir_remote_init(void);

/**
 * @brief   Process one cycle of remote control logic.
 * @param   running  true = car is active, send motor commands.
 *                   false = only drain RMT buffer, don't move.
 * @note    Call at ~100 Hz from control_task.
 *          Always call (even when stopped) to keep RMT buffer drained.
 *          Auto-stops after 200ms without command (safety timeout).
 */
void app_ir_remote_task(bool running);

/**
 * @brief   Get current context (for debug display).
 */
const ir_remote_ctx_t *app_ir_remote_get_ctx(void);

#ifdef __cplusplus
}
#endif

#endif /* APP_IR_REMOTE_H */

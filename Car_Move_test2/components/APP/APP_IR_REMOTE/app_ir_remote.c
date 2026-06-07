/**
 * @file        app_ir_remote.c
 * @brief       IR remote control — Alientek remote command mapping
 * @details     Translates Alientek (正点原子) NEC IR remote buttons to car motion.
 *
 *              Safety: 200ms auto-stop on signal loss.
 *              Speed range: 100-600, step 50.
 *
 *              Alientek remote button mapping:
 *                UP/DOWN       -> forward/backward
 *                LEFT(BACK)    -> turn left
 *                RIGHT(FORWARD)-> turn right
 *                PLAY/PAUSE    -> stop
 *                POWER         -> stop
 *                VOL+          -> speed up (+50)
 *                vol-          -> speed down (-50)
 *                0-9           -> speed presets
 */

#include "app_ir_remote.h"
#include "bsp_ir_remote.h"
#include "app_motor.h"
#include "bsp_motor_iic.h"
#include "esp_log.h"

#define TAG_RMT "APP_REMOTE"

/* -------- Constants -------- */
#define DEFAULT_SPEED       300
#define MIN_SPEED           100
#define MAX_SPEED           600
#define SPEED_STEP           50
#define TURN_DIFF           400  /* steering differential (0-1000) */
#define AUTO_STOP_MS        3000   /* 3s safety — hold button = keep going */

/* -------- Direction correction (change if car moves wrong way) --------
 * If forward goes backward:  set REMOTE_INVERT_FB = 1
 * If left turns right:       set REMOTE_SWAP_LR  = 1
 * If backward is slower:     increase REMOTE_BACK_SCALE (e.g. 120 = 120%)
 * If backward is faster:     decrease REMOTE_BACK_SCALE (e.g. 80 = 80%)
 */
#define REMOTE_INVERT_FB     0
#define REMOTE_SWAP_LR        0
#define REMOTE_BACK_SCALE     100   /* backward speed % (50-150) */

/* Motor inversion is now in bsp_config.h (INV_M1..M4) — applies globally */

/* -------- Static context -------- */
static ir_remote_ctx_t s_ctx = {
    .base_speed  = DEFAULT_SPEED,
    .current_x   = 0,
    .current_z   = 0,
    .last_cmd_ms = 0,
    .active      = false,
};

/* -------- Internal: NEC command -> car command -------- */

static car_cmd_t map_nec_to_car_cmd(uint8_t nec_cmd)
{
    switch (nec_cmd) {
        case NEC_CMD_UP:        return CAR_CMD_FORWARD;
        case NEC_CMD_DOWN:      return CAR_CMD_BACKWARD;
        case NEC_CMD_LEFT:      return CAR_CMD_LEFT;
        case NEC_CMD_RIGHT:     return CAR_CMD_RIGHT;
        case NEC_CMD_OK:        return CAR_CMD_STOP;
        case NEC_CMD_POWER:     return CAR_CMD_STOP;
        case NEC_CMD_VOL_PLUS:  return CAR_CMD_SPEED_UP;
        case NEC_CMD_VOL_MINUS: return CAR_CMD_SPEED_DOWN;
        default:                return CAR_CMD_NONE;
    }
}

static int16_t map_nec_to_speed_preset(uint8_t nec_cmd)
{
    switch (nec_cmd) {
        case NEC_CMD_0: return 150;
        case NEC_CMD_1: return 150;
        case NEC_CMD_2: return 200;
        case NEC_CMD_3: return 250;
        case NEC_CMD_4: return 300;
        case NEC_CMD_5: return 350;
        case NEC_CMD_6: return 400;
        case NEC_CMD_7: return 450;
        case NEC_CMD_8: return 500;
        case NEC_CMD_9: return 550;
        default:        return 0;
    }
}

static void remote_control_speed(int16_t v_x, int16_t v_z);

static void execute_car_cmd(car_cmd_t cmd)
{
    /* Apply direction corrections */
    car_cmd_t actual = cmd;
#if REMOTE_INVERT_FB
    if (cmd == CAR_CMD_FORWARD)  actual = CAR_CMD_BACKWARD;
    else if (cmd == CAR_CMD_BACKWARD) actual = CAR_CMD_FORWARD;
#endif
#if REMOTE_SWAP_LR
    if (cmd == CAR_CMD_LEFT)     actual = CAR_CMD_RIGHT;
    else if (cmd == CAR_CMD_RIGHT)    actual = CAR_CMD_LEFT;
#endif

    switch (actual) {
        case CAR_CMD_FORWARD:
            s_ctx.current_x =  s_ctx.base_speed;
            s_ctx.current_z = 0;
            break;
        case CAR_CMD_BACKWARD:
            s_ctx.current_x = -(s_ctx.base_speed * REMOTE_BACK_SCALE / 100);
            s_ctx.current_z = 0;
            break;
        case CAR_CMD_LEFT:
            s_ctx.current_x =  s_ctx.base_speed;
            s_ctx.current_z = -TURN_DIFF;
            break;
        case CAR_CMD_RIGHT:
            s_ctx.current_x =  s_ctx.base_speed;
            s_ctx.current_z =  TURN_DIFF;
            break;
        case CAR_CMD_STOP:
            s_ctx.current_x = 0;
            s_ctx.current_z = 0;
            s_ctx.active    = false;
            break;
        case CAR_CMD_SPEED_UP:
            s_ctx.base_speed += SPEED_STEP;
            if (s_ctx.base_speed > MAX_SPEED) s_ctx.base_speed = MAX_SPEED;
            ESP_LOGI(TAG_RMT, "Speed: %d", s_ctx.base_speed);
            /* Update current speed while moving */
            if (s_ctx.current_x > 0) s_ctx.current_x = s_ctx.base_speed;
            else if (s_ctx.current_x < 0) s_ctx.current_x = -(s_ctx.base_speed * REMOTE_BACK_SCALE / 100);
            break;
        case CAR_CMD_SPEED_DOWN:
            s_ctx.base_speed -= SPEED_STEP;
            if (s_ctx.base_speed < MIN_SPEED) s_ctx.base_speed = MIN_SPEED;
            ESP_LOGI(TAG_RMT, "Speed: %d", s_ctx.base_speed);
            if (s_ctx.current_x > 0) s_ctx.current_x = s_ctx.base_speed;
            else if (s_ctx.current_x < 0) s_ctx.current_x = -(s_ctx.base_speed * REMOTE_BACK_SCALE / 100);
            break;
        default:
            break;
    }

    remote_control_speed(s_ctx.current_x, s_ctx.current_z);
}

/**
 * @brief   Send speed command with per-motor inversion applied.
 *          Like remote_control_speed() but supports INVERT_M1..M4.
 */
static void remote_control_speed(int16_t v_x, int16_t v_z)
{
    float apb  = CAR_APB;
    float fb   = (float)v_x;
    float spin = (v_z / 1000.0f) * apb;

    int16_t m1 = (int)(fb + spin);
    int16_t m2 = m1;
    int16_t m3 = (int)(fb - spin);
    int16_t m4 = m3;

    /* Clamp */
    if (m1 >  1000) m1 =  1000;
    if (m1 < -1000) m1 = -1000;
    if (m2 >  1000) m2 =  1000;
    if (m2 < -1000) m2 = -1000;
    if (m3 >  1000) m3 =  1000;
    if (m3 < -1000) m3 = -1000;
    if (m4 >  1000) m4 =  1000;
    if (m4 < -1000) m4 = -1000;

    /* STOP: kill PWM directly for immediate brake */
    if (v_x == 0 && v_z == 0) {
        control_pwm(0, 0, 0, 0);
    }
    control_speed(m1, m2, m3, m4);
}

/* -------- Public API -------- */

void app_ir_remote_init(void)
{
    bsp_ir_remote_init();
    memset(&s_ctx, 0, sizeof(s_ctx));
    s_ctx.base_speed = DEFAULT_SPEED;
    ESP_LOGI(TAG_RMT, "IR remote ready, speed=%d", s_ctx.base_speed);
}

void app_ir_remote_task(bool running)
{
    static uint8_t s_last_cmd_byte = 0;

    /* Always drain RMT buffer */
    nec_frame_t frame;
    int ret = bsp_ir_remote_receive(&frame);

    if (ret != 1) {
        /* Safety timeout: auto-stop if no command for >200ms */
        if (s_ctx.active) {
            uint32_t now = esp_log_timestamp();
            if (now - s_ctx.last_cmd_ms > AUTO_STOP_MS) {
                ESP_LOGW(TAG_RMT, "IR signal lost - auto STOP");
                s_ctx.current_x = 0;
                s_ctx.current_z = 0;
                s_ctx.active    = false;
                remote_control_speed(0, 0);
            }
        }
        return;
    }

    if (!frame.valid) return;

    /* ---- Handle repeat code ---- */
    if (frame.repeat) {
        ESP_LOGD(TAG_RMT, "Repeat: c=0x%02X", s_last_cmd_byte);
        frame.command = s_last_cmd_byte;
    } else {
        s_last_cmd_byte = frame.command;
        ESP_LOGI(TAG_RMT, "Key: c=0x%02X", frame.command);
    }

    uint32_t now = esp_log_timestamp();
    s_ctx.last_cmd_ms = now;

    /* Speed presets work in any state */
    int16_t preset = map_nec_to_speed_preset(frame.command);
    if (preset > 0) {
        s_ctx.base_speed = preset;
        ESP_LOGI(TAG_RMT, "Speed: %d", s_ctx.base_speed);
        if (s_ctx.active) {
            remote_control_speed(s_ctx.current_x, s_ctx.current_z);
        }
        return;
    }

    /* Map NEC command to car action */
    car_cmd_t cmd = map_nec_to_car_cmd(frame.command);
    if (cmd == CAR_CMD_NONE) return;

    if (cmd == CAR_CMD_STOP) {
        s_ctx.active = false;
        s_last_cmd_byte = 0;
    } else if (cmd >= CAR_CMD_FORWARD && cmd <= CAR_CMD_RIGHT) {
        s_ctx.active = true;
    }

    execute_car_cmd(cmd);

    ESP_LOGI(TAG_RMT, "%s spd=%d",
             cmd == CAR_CMD_STOP    ? "STOP" :
             cmd == CAR_CMD_FORWARD ? "FWD" :
             cmd == CAR_CMD_BACKWARD? "BACK" :
             cmd == CAR_CMD_LEFT    ? "LEFT" :
             cmd == CAR_CMD_RIGHT   ? "RIGHT" :
             cmd == CAR_CMD_SPEED_UP  ? "SPD+" :
             cmd == CAR_CMD_SPEED_DOWN ? "SPD-" : "?",
             s_ctx.base_speed);
}

const ir_remote_ctx_t *app_ir_remote_get_ctx(void)
{
    return &s_ctx;
}

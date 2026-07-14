/**
 * @file        app_vision.c
 * @brief       Jetson vision-follow UART receiver and motor control.
 * @details     Receives binary motion frames from Jetson Orin Nano via
 *              UART2 (GPIO18 RX, GPIO17 TX, 115200 8N1).
 *
 *              Frame format (same state machine as STM32 uart_cmd.c):
 *                AA BB CMD LEN DATA[0..LEN-1] CHECKSUM FF
 *
 *              CMD 0x05 (MOVE) — 4-byte payload:
 *                vx (int16 big-endian) + vz (int16 big-endian)
 *
 *              Auto-stop: if no frame arrives for VISION_AUTOSTOP_MS,
 *              the car is brought to a halt.
 */

#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/uart.h"
#include "esp_timer.h"
#include "esp_log.h"
#include "bsp_config.h"
#include "app_motor.h"          /* motion_car_control(vx, vy, vz) */

/* Forward declaration of global mode/run state (defined in main.c) */
extern volatile int  g_mode;       /* car_mode_t enum from main.c */
extern volatile bool g_car_running;

#define JETSON_CMD_MOVE    0x05
#define JETSON_MOVE_LEN    4       /* vx(2) + vz(2) */
#define MAX_DATA_LEN       16

/* -------- Frame type -------- */
typedef struct {
    uint8_t cmd;
    uint8_t len;
    uint8_t data[MAX_DATA_LEN];
} JetsonFrame;

/* -------- State machine for binary frame parsing -------- */
typedef enum {
    S_HEAD1,
    S_HEAD2,
    S_CMD,
    S_LEN,
    S_DATA,
    S_CHKSUM,
    S_TAIL,
} ParseState;

/**
 * @brief  Feed one byte into the frame parser.
 * @return 1 if a complete, valid frame was decoded (copied to *out),
 *         0 otherwise.
 */
static int parse_byte(uint8_t b, JetsonFrame *out)
{
    static ParseState state = S_HEAD1;
    static JetsonFrame pend;
    static uint8_t    idx = 0, chk = 0;

    switch (state) {
    case S_HEAD1:
        if (b == 0xAA) state = S_HEAD2;
        break;
    case S_HEAD2:
        state = (b == 0xBB) ? S_CMD : S_HEAD1;
        break;
    case S_CMD:
        pend.cmd = b;
        chk = b;
        state = S_LEN;
        break;
    case S_LEN:
        pend.len = b;
        chk += b;
        idx = 0;
        state = (b == 0) ? S_CHKSUM : S_DATA;
        break;
    case S_DATA:
        if (idx < MAX_DATA_LEN) {
            pend.data[idx] = b;
        }
        chk += b;
        if (++idx >= pend.len) state = S_CHKSUM;
        break;
    case S_CHKSUM:
        state = ((chk & 0xFF) == b) ? S_TAIL : S_HEAD1;
        break;
    case S_TAIL:
        state = S_HEAD1;
        if (b == 0xFF) {
            *out = pend;
            return 1;
        }
        break;
    }
    return 0;
}

/**
 * @brief  Jetson UART RX task.
 * @details Polls UART2 every 20 ms for incoming frames. When a valid
 *          MOVE frame (CMD=0x05, LEN=4) arrives and the system is in
 *          MODE_VISION with the car running, it calls motion_car_control().
 *
 *          If no frame is received for VISION_AUTOSTOP_MS, the car stops
 *          automatically (communication loss protection).
 */
void jetson_uart_task(void *arg)
{
    uint8_t     buf[64];
    JetsonFrame f;
    int64_t     last_rx_us = esp_timer_get_time();
    bool        first_byte_logged = false;

    while (1) {
        int n = uart_read_bytes(JETSON_UART_PORT, buf, sizeof(buf),
                                pdMS_TO_TICKS(20));
        if (n > 0) {
            if (!first_byte_logged) {
                ESP_LOGI(TAG, "Jetson UART online (first byte: 0x%02X)", buf[0]);
                first_byte_logged = true;
            }
            for (int i = 0; i < n; i++) {
                if (parse_byte(buf[i], &f) &&
                    f.cmd == JETSON_CMD_MOVE &&
                    f.len  == JETSON_MOVE_LEN) {
                    /* Big-endian: data[0]<<8 | data[1] = vx,
                     *             data[2]<<8 | data[3] = vz */
                    int16_t vx = (int16_t)((f.data[0] << 8) | f.data[1]);
                    int16_t vz = (int16_t)((f.data[2] << 8) | f.data[3]);

                    /* Only drive motors in vision mode when car is running */
                    if (g_mode == 2 && g_car_running) {   /* MODE_VISION = 2 */
                        motion_car_control(vx, 0, vz);    /* v_y = 0: no strafe */
                    }
                    last_rx_us = esp_timer_get_time();
                }
            }
        }

        /* Communication timeout protection: auto-stop if no data */
        if ((esp_timer_get_time() - last_rx_us) > (int64_t)VISION_AUTOSTOP_MS * 1000) {
            if (g_mode == 2) {    /* MODE_VISION */
                motion_car_control(0, 0, 0);
            }
            last_rx_us = esp_timer_get_time();    /* prevent repeated stop calls */
        }
    }
}

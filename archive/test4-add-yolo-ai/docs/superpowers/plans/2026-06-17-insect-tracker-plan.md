# OV5640 Insect Tracker Full Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Build a dual-mode insect tracking system — OV5640 → STM32F407 DCMI (onboard blob tracking) OR PC/K230D YOLO → UART2 → STM32F407 → Kalman+PID → 2D gimbal servos + ESP32-S3 omnidirectional mecanum chassis via $O protocol frames.

**Architecture:** Incremental extension (Approach A). Reuse existing Kalman/PID/servo/UART bridge modules. Add OV5640 DCMI+SCCB driver, blob tracker, watchdog, and error code modules. Completely rewrite 04_uart1 ESP32 project — remove all IR line-following, replace with 2-task architecture (UART receive + mecanum kinematics).

**Tech Stack:** STM32F407 (Keil MDK + FreeRTOS + HAL), ESP32-S3 (ESP-IDF v5.4.4 + CMake), Python 3 (YOLOv8 + OpenCV + pyserial), C99 for embedded firmware.

**Spec:** [2026-06-17-insect-tracker-full-design.md](../specs/2026-06-17-insect-tracker-full-design.md)

---

## File Structure

```
1-3/USER/                           STM32F407 application (Keil MDK)
├── config.h             [MODIFY]   Add DCMI pins, MODE enum, HSV thresholds, servo pin reassignment (PA0)
├── main.c               [MODIFY]   Add OV5640 init, blob_tracker init, dual-mode dispatch, watchdog feed
├── ov5640.c/h           [NEW]      OV5640 SCCB init reg table, DCMI config, DMA double-buffer
├── blob_tracker.c/h     [NEW]      RGB→HSV conversion, threshold segmentation, motion detection
├── tracker.c/h          [MODIFY]   Add dual-mode data source switch, cooperative decision matrix
├── servo.c/h            [MODIFY]   TIM2_CH1 for X-axis, three-profile PID, soft limits
├── protocol.c/h         [MODIFY]   Add $O/$C/$S/$E frame parsers/builders
├── uart_bridge.c/h      [MODIFY]   $C command echo confirmation, $E error report
├── watchdog.c/h         [NEW]      IWDG 10ms feed, task monitor hook, KF divergence detect
├── error.c/h            [NEW]      Error code registry, LED flash encoder, $E sender
├── kalman.c/h           [REUSE]    No changes — existing 4-state 2D CV model
├── pid.c/h              [REUSE]    No changes — existing deadband+anti-windup
└── stm32f4xx_it.c       [MODIFY]   Add DCMI_IRQHandler, adjust USART2 ISR for dual-mode

04_uart1/                           ESP32-S3 chassis (ESP-IDF CMake)
├── main/
│   └── main.c           [REWRITE]  app_main: init+NVS, start 2 tasks+motor+UART2+key+LED
├── components/
│   ├── APP/
│   │   ├── CMakeLists.txt  [MODIFY]  Remove IRTRACKING, add APP_CHASSIS
│   │   ├── APP_TRACKING/   [REWRITE] Parse $O frames, motion watchdog
│   │   ├── APP_MOTOR/      [MODIFY]  Full mecanum kinematics, v_z→rotation
│   │   ├── APP_CHASSIS/    [NEW]     Top-level chassis control task
│   │   └── IRTRACKING/     [DELETE]  Remove entire IR line-following
│   ├── BSP/
│   │   └── BSP_UART/       [MODIFY]  Remove IR_UART_PORT init
│   └── CF/CONFIGURE/
│       └── bsp_config.h    [MODIFY]  Remove IR_UART pins, add chassis configs
└── CMakeLists.txt           [MODIFY]  Reflect component changes

tools/
└── insect_tracker.py        [MODIFY]  Add $O monitor mode, $S heartbeat display
```

---

### Task S1.0: Clean Slate — Remove all IR line-following from 04_uart1

**Files:**
- Delete: `04_uart1/components/APP/IRTRACKING/app_irtracking.c`
- Delete: `04_uart1/components/APP/IRTRACKING/app_irtracking.h`
- Modify: `04_uart1/components/APP/CMakeLists.txt`
- Modify: `04_uart1/main/main.c`
- Modify: `04_uart1/components/CF/CONFIGURE/bsp_config.h`

- [ ] **Step 1: Delete IRTRACKING files**

```bash
rm /d/Claude/Carmer/04_uart1/components/APP/IRTRACKING/app_irtracking.c
rm /d/Claude/Carmer/04_uart1/components/APP/IRTRACKING/app_irtracking.h
rmdir /d/Claude/Carmer/04_uart1/components/APP/IRTRACKING
```

- [ ] **Step 2: Remove IRTRACKING from APP CMakeLists.txt**

Read [04_uart1/components/APP/CMakeLists.txt](04_uart1/components/APP/CMakeLists.txt), then edit — remove the `IRTRACKING` entry, add `APP_CHASSIS` placeholder:

```cmake
idf_component_register(
    SRCS
        "APP_MOTOR/app_motor.c"
        "APP_TRACKING/app_tracking.c"
        "APP_USART/app_usart.c"
        "APP_CHASSIS/app_chassis.c"
    INCLUDE_DIRS
        "."
        "APP_MOTOR"
        "APP_TRACKING"
        "APP_USART"
        "APP_CHASSIS"
)
```

- [ ] **Step 3: Remove IR_UART references from bsp_config.h**

Edit [04_uart1/components/CF/CONFIGURE/bsp_config.h](04_uart1/components/CF/CONFIGURE/bsp_config.h) — remove the IR_UART_PORT/TX/RX/BAUDRATE block entirely (lines 24-28 of current file). Keep only:

```c
#ifndef BSP_CONFIG_H
#define BSP_CONFIG_H

#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "driver/uart.h"
#include "driver/i2c_master.h"
#include "esp_timer.h"
#include "esp_log.h"

/* -------- Pin Definitions -------- */

/* I2C for motor driver module (address 0x26) */
#define I2C_SCL_GPIO        GPIO_NUM_4
#define I2C_SDA_GPIO        GPIO_NUM_5
#define I2C_MASTER_PORT     I2C_NUM_0
#define I2C_MASTER_FREQ     100000

/* -------- Type aliases -------- */
typedef uint8_t  u8;
typedef uint16_t u16;
typedef uint32_t u32;

/* -------- Motor chassis type -------- */
#define MOTOR_TYPE 2

/* -------- Debug tag -------- */
#define TAG "CHASSIS"

/* -------- Tracking UART (from STM32F407) -------- */
#define TRACK_UART_PORT     UART_NUM_2
#define TRACK_UART_TX       GPIO_NUM_16
#define TRACK_UART_RX       GPIO_NUM_15
#define TRACK_UART_BAUDRATE 115200

/* -------- Chassis safety -------- */
#define MOTION_CMD_TIMEOUT_MS  1000   /* 1s no cmd → stop */
#define BAT_ADC_CHANNEL        ADC_CHANNEL_0
#define BAT_ADC_UNIT           ADC_UNIT_1

#endif
```

- [ ] **Step 4: Rewrite main.c — remove all IR/巡线 tasks**

Replace [04_uart1/main/main.c](04_uart1/main/main.c) entirely:

```c
#include "bsp_config.h"
#include "bsp_uart.h"
#include "bsp_motor_iic.h"
#include "app_motor.h"
#include "app_chassis.h"
#include "app_tracking.h"
#include "key.h"
#include "led.h"
#include "nvs_flash.h"
#include "esp_system.h"

#define TRACK_UART_STACK    3072
#define CHASSIS_CTL_STACK   4096
#define KEY_TASK_STACK      2560
#define TRACK_UART_PRIO     9
#define CHASSIS_CTL_PRIO    10
#define KEY_TASK_PRIO       5

static volatile bool g_chassis_running = false;

/*
 * Task A — UART command receiver.
 * Reads $O,$M,$C frames from STM32, parses into MotionCmd_t,
 * resets watchdog timer on each valid frame.
 */
static void track_uart_task(void *arg)
{
    uint8_t rx_buf[512];
    uint8_t line_buf[96];
    uint16_t line_idx = 0;
    uint32_t last_cmd_ms = 0;
    bool first_cmd = true;

    while (1) {
        int n = uart_read_bytes(TRACK_UART_PORT, rx_buf, sizeof(rx_buf),
                                pdMS_TO_TICKS(10));
        uint32_t now_ms = esp_timer_get_time() / 1000;

        for (int i = 0; i < n; i++) {
            if (line_idx < sizeof(line_buf) - 1) {
                line_buf[line_idx++] = rx_buf[i];
            }
            if (rx_buf[i] == '#') {
                line_buf[line_idx] = '\0';
                MotionCmd_t cmd = app_tracking_parse(line_buf, line_idx);
                line_idx = 0;

                if (cmd.valid) {
                    if (!g_chassis_running) {
                        g_chassis_running = true;
                        ESP_LOGI(TAG, "First motion cmd — chassis ACTIVE");
                    }
                    chassis_set_command(cmd);
                    last_cmd_ms = now_ms;
                    if (first_cmd) {
                        ESP_LOGI(TAG, "Tracking UART online (first cmd: v_x=%d v_y=%d rot=%d)",
                                 cmd.v_x, cmd.v_y, cmd.v_z);
                        first_cmd = false;
                    }
                }
            }
            if (line_buf[0] != '$') {
                line_idx = 0;
            }
        }

        /* Watchdog: stop if no command within timeout */
        if (g_chassis_running &&
            (now_ms - last_cmd_ms) > MOTION_CMD_TIMEOUT_MS) {
            ESP_LOGW(TAG, "Motion cmd timeout %dms — emergency stop",
                     MOTION_CMD_TIMEOUT_MS);
            MotionCmd_t stop = { .v_x = 0, .v_y = 0, .v_z = 0, .valid = 1 };
            chassis_set_command(stop);
            g_chassis_running = false;
        }
    }
}

/*
 * Task B — chassis motor control loop (100Hz).
 * Runs mecanum kinematics + I2C motor output.
 */
static void chassis_ctl_task(void *arg)
{
    TickType_t last_wake = xTaskGetTickCount();

    while (1) {
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(10));
        if (g_chassis_running) {
            chassis_tick();
        }
    }
}

/*
 * Task C — button handler.
 * BOOT toggles chassis run/stop.
 */
static void key_task(void *arg)
{
    while (1) {
        uint8_t key = key_scan(0);
        if (key == BOOT_PRES) {
            g_chassis_running = !g_chassis_running;
            if (g_chassis_running) {
                ESP_LOGI(TAG, ">>> Chassis STARTED <<<");
                LED(0);
            } else {
                ESP_LOGI(TAG, ">>> Chassis STOPPED <<<");
                LED(1);
                control_speed(0, 0, 0, 0);
            }
        }
        vTaskDelay(pdMS_TO_TICKS(50));
    }
}

void app_main(void)
{
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        nvs_flash_erase();
        nvs_flash_init();
    }

    ESP_LOGI(TAG, "========================================");
    ESP_LOGI(TAG, " Omnidirectional Mecanum Chassis");
    ESP_LOGI(TAG, " Platform: ESP32-S3 (DNESP32S3)");
    ESP_LOGI(TAG, "========================================");

    /* Hardware init */
    led_init();
    LED(1);  /* LED off initially */
    key_init();
    motor_iic_init();
    app_tracking_init();

    /* Motor config */
    set_motor_config(MOTOR_TYPE);

    /* Start tasks */
    xTaskCreate(track_uart_task, "track_uart", TRACK_UART_STACK, NULL,
                TRACK_UART_PRIO, NULL);
    xTaskCreate(chassis_ctl_task, "chassis_ctl", CHASSIS_CTL_STACK, NULL,
                CHASSIS_CTL_PRIO, NULL);
    xTaskCreate(key_task, "key_task", KEY_TASK_STACK, NULL,
                KEY_TASK_PRIO, NULL);

    ESP_LOGI(TAG, "Ready. BOOT button to start/stop. Waiting for $O frames...");
}
```

- [ ] **Step 5: Verify IR-free build compiles**

```bash
cd /d/Claude/Carmer/04_uart1
idf.py build 2>&1 | tail -20
```

Expected: Build succeeds with "Project build complete". Any errors about missing IR symbols should be resolved.

- [ ] **Step 6: Commit**

```bash
cd /d/Claude/Carmer
git add -A
git commit -m "feat(s1): remove IR line-following, rewrite 04_uart1 main.c as omnidirectional chassis

Delete app_irtracking.c/h. Replace app_main with 3-task architecture
(track_uart, chassis_ctl, key). All IR_UART references removed from
bsp_config.h and CMakeLists.txt.

Co-Authored-By: Claude <noreply@anthropic.com>"
```

---

### Task S1.1: Create APP_CHASSIS — mecanum kinematics + motor control

**Files:**
- Create: `04_uart1/components/APP/APP_CHASSIS/app_chassis.c`
- Create: `04_uart1/components/APP/APP_CHASSIS/app_chassis.h`

- [ ] **Step 1: Write app_chassis.h**

```c
#ifndef APP_CHASSIS_H
#define APP_CHASSIS_H

#include "bsp_config.h"
#include "app_tracking.h"

void chassis_set_command(MotionCmd_t cmd);
void chassis_tick(void);

#endif
```

- [ ] **Step 2: Write app_chassis.c**

```c
#include "app_chassis.h"
#include "app_motor.h"
#include "bsp_motor_iic.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

/* Current motion command (set by UART task, consumed by control task) */
static MotionCmd_t g_current_cmd = {0};
static portMUX_TYPE g_cmd_lock = portMUX_INITIALIZER_UNLOCKED;

/* Deadband: ignore tiny commands to prevent motor whine */
#define CMD_DEADBAND  20

void chassis_set_command(MotionCmd_t cmd)
{
    portENTER_CRITICAL(&g_cmd_lock);
    g_current_cmd = cmd;
    portEXIT_CRITICAL(&g_cmd_lock);
}

/*
 * Mecanum wheel kinematics.
 *
 * Wheel layout (top-down view, +x forward, +y right, +z CW rotation):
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
static inline int16_t clamp_speed(int s)
{
    if (s >  1000) return  1000;
    if (s < -1000) return -1000;
    return (int16_t)s;
}

void chassis_tick(void)
{
    MotionCmd_t cmd;
    portENTER_CRITICAL(&g_cmd_lock);
    cmd = g_current_cmd;
    portEXIT_CRITICAL(&g_cmd_lock);

    if (!cmd.valid) {
        control_speed(0, 0, 0, 0);
        return;
    }

    /* Apply deadband */
    int16_t vx = cmd.v_x, vy = cmd.v_y, rot = cmd.v_z;
    if (abs(vx) < CMD_DEADBAND) vx = 0;
    if (abs(vy) < CMD_DEADBAND) vy = 0;
    if (abs(rot) < CMD_DEADBAND) rot = 0;

    if (vx == 0 && vy == 0 && rot == 0) {
        control_speed(0, 0, 0, 0);
        return;
    }

    float apb = CAR_APB;
    float rot_term = (rot / 1000.0f) * apb;

    int16_t m1 = clamp_speed((int)(vx - vy - rot_term));
    int16_t m2 = clamp_speed((int)(vx + vy + rot_term));
    int16_t m3 = clamp_speed((int)(vx + vy - rot_term));
    int16_t m4 = clamp_speed((int)(vx - vy + rot_term));

    control_speed(m1, m2, m3, m4);
}
```

- [ ] **Step 3: Update app_tracking.h — add rot field to MotionCmd_t**

Edit [04_uart1/components/APP/APP_TRACKING/app_tracking.h](04_uart1/components/APP/APP_TRACKING/app_tracking.h):

```c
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
```

- [ ] **Step 4: Update app_tracking.c — parse $O (4-field) and $M (3-field)**

Replace [04_uart1/components/APP/APP_TRACKING/app_tracking.c](04_uart1/components/APP/APP_TRACKING/app_tracking.c):

```c
#include "app_tracking.h"
#include "driver/uart.h"

#define TRACK_RX_BUF_SIZE 512

volatile uint8_t g_track_mode = 0;

void app_tracking_init(void)
{
    uart_config_t uart_config = {
        .baud_rate = 115200,
        .data_bits = UART_DATA_8_BITS,
        .parity    = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
    };
    uart_param_config(UART_NUM_2, &uart_config);
    uart_set_pin(UART_NUM_2, TRACK_UART_TX, TRACK_UART_RX,
                 UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
    uart_driver_install(UART_NUM_2, TRACK_RX_BUF_SIZE, 0, 0, NULL, 0);
    ESP_LOGI(TAG, "UART2 (tracking) init: TX=GPIO%d RX=GPIO%d @ %d",
             TRACK_UART_TX, TRACK_UART_RX, TRACK_UART_BAUDRATE);
}

MotionCmd_t app_tracking_parse(const uint8_t *data, uint16_t len)
{
    MotionCmd_t cmd = {0};

    /* Minimum: $X,v# = 5 chars */
    if (len < 5 || data[0] != '$' || data[len-1] != '#') return cmd;

    char type = data[1];

    /* $M,v_x,v_y,v_z# or $O,v_x,v_y,v_z,rot# */
    if (type != 'M' && type != 'O') return cmd;

    /* Skip "$X," */
    char buf[96];
    uint16_t copy_len = (len - 4) < (sizeof(buf) - 1) ? (len - 4) : (sizeof(buf) - 1);
    memcpy(buf, data + 3, copy_len);
    buf[copy_len] = '\0';

    char *tok = strtok(buf, ",");
    if (!tok) return cmd;
    cmd.v_x = atoi(tok);

    tok = strtok(NULL, ",");
    if (!tok) return cmd;
    cmd.v_y = atoi(tok);

    tok = strtok(NULL, ",");
    if (!tok) return cmd;
    cmd.v_z = atoi(tok);   /* For $M this is v_z (yaw); for $O this is rot */

    /* $O has 4th field (reserved v_z=0), $M only has 3.
     * For $O we store rot in v_z since MotionCmd_t uses v_z for rotation. */
    cmd.valid = 1;
    return cmd;
}
```

- [ ] **Step 5: Clean up BSP_UART — remove IR_UART references**

Grep for `bsp_uart_ir_init` and `IR_UART` in the whole 04_uart1 directory to confirm nothing remains. Read [04_uart1/components/BSP/BSP_UART/bsp_uart.c](04_uart1/components/BSP/BSP_UART/bsp_uart.c) and remove any IR_UART init function if present. Remove `#include "app_irtracking.h"` from all files.

- [ ] **Step 6: Build and verify**

```bash
cd /d/Claude/Carmer/04_uart1
idf.py build 2>&1 | tail -30
```

Expected: Build success, no references to IR/irtracking/line_walking.

- [ ] **Step 7: Commit**

```bash
git add -A
git commit -m "feat(s1.1): add APP_CHASSIS mecanum kinematics, update tracking parser for $O

New app_chassis.c handles 4-wheel mecanum inverse kinematics with
deadband and speed clamping. app_tracking_parse now supports both
$M (3-field legacy) and $O (4-field omnidirectional) frame formats.

Co-Authored-By: Claude <noreply@anthropic.com>"
```

---

### Task S2.0: Extend STM32 protocol — add $O/$C/$S/$E frames

**Files:**
- Modify: `1-3/USER/protocol.h`
- Modify: `1-3/USER/protocol.c`

- [ ] **Step 1: Extend protocol.h — new frame types and config command enum**

Read [1-3/USER/protocol.h](1-3/USER/protocol.h), replace with:

```c
#ifndef PROTOCOL_H
#define PROTOCOL_H

#include "config.h"

/* ---- Detection (from YOLO or blob tracker) ---- */
typedef struct {
    uint8_t  valid;
    uint8_t  cls;
    uint16_t x, y, w, h;
    uint8_t  conf;
} Detection_t;

/* ---- Omnidirectional motion command ---- */
typedef struct {
    int16_t v_x;    /* forward */
    int16_t v_y;    /* lateral */
    int16_t v_z;    /* reserved (0) */
    int16_t rot;    /* rotation */
} MotionCmd_t;

/* ---- ESP32 status feedback ---- */
typedef struct {
    uint16_t bat_mv;
    uint8_t  err_code;
    uint8_t  track_state;
} StatusFrame_t;

/* ---- Config command types ---- */
typedef enum {
    CFG_KF_Q_POS = 0,
    CFG_KF_Q_VEL,
    CFG_KF_R_X,
    CFG_KF_R_Y,
    CFG_KF_RATIO_FAR,
    CFG_KF_RATIO_NEAR,
    CFG_PID_PROFILE,
    CFG_SERVO_X_CENTER,
    CFG_SERVO_Y_CENTER,
    CFG_TRACK_MODE,
    CFG_AREA_REF,
    CFG_HSV_H_MIN,
    CFG_HSV_H_MAX,
    CFG_HSV_S_MIN,
    CFG_HSV_S_MAX,
    CFG_HSV_V_MIN,
    CFG_HSV_V_MAX,
    CFG_SYS_RESET,
    CFG_COUNT
} ConfigParam_t;

/* ---- Tracking mode ---- */
typedef enum {
    MODE_AI      = 0,   /* YOLO via UART2 */
    MODE_ONBOARD = 1,   /* OV5640 DCMI blob tracker */
} TrackMode_t;

/* ---- Frame types ---- */
typedef enum {
    FRAME_NONE = 0,
    FRAME_T,       /* $T — YOLO detection */
    FRAME_N,       /* $N — no target heartbeat */
    FRAME_M,       /* $M — motion (legacy 3-field) */
    FRAME_O,       /* $O — motion (new 4-field) */
    FRAME_S,       /* $S — status feedback from ESP32 */
    FRAME_C,       /* $C — config command */
    FRAME_D,       /* $D — debug output */
    FRAME_E,       /* $E — error report */
} FrameType_t;

/* ---- Frame type byte ---- */
#define FRAME_CHAR_T  'T'
#define FRAME_CHAR_N  'N'
#define FRAME_CHAR_M  'M'
#define FRAME_CHAR_O  'O'
#define FRAME_CHAR_S  'S'
#define FRAME_CHAR_C  'C'
#define FRAME_CHAR_D  'D'
#define FRAME_CHAR_E  'E'

/* ---- State names ---- */
typedef enum {
    STATE_IDLE      = 0,
    STATE_TRACKING  = 1,
    STATE_APPROACH  = 2,
    STATE_IN_RANGE  = 3,
    STATE_RETREAT   = 4
} TrackState_t;

/* ---- Parsers ---- */
uint8_t     protocol_parse_frame(const uint8_t *buf, uint16_t len, Detection_t *det);
FrameType_t protocol_get_type(const uint8_t *buf, uint16_t len);
uint8_t     protocol_parse_status(const uint8_t *buf, uint16_t len, StatusFrame_t *s);
uint8_t     protocol_parse_config(const uint8_t *buf, uint16_t len,
                                   ConfigParam_t *param, float *val);

/* ---- Builders ---- */
uint8_t protocol_build_motion(char *buf, uint16_t buf_size,
                               int16_t v_x, int16_t v_y, int16_t v_z);
uint8_t protocol_build_omni(char *buf, uint16_t buf_size,
                              int16_t v_x, int16_t v_y, int16_t v_z, int16_t rot);
uint8_t protocol_build_status(char *buf, uint16_t buf_size,
                               uint16_t bat_mv, uint8_t err, uint8_t state);
uint8_t protocol_build_config_ack(char *buf, uint16_t buf_size,
                                   ConfigParam_t param, float val);
uint8_t protocol_build_error(char *buf, uint16_t buf_size, uint8_t code);
uint8_t protocol_build_debug(char *buf, uint16_t buf_size, const char *msg);

const char* state_name(TrackState_t s);
const char* mode_name(TrackMode_t m);

#endif
```

- [ ] **Step 2: Extend protocol.c — implement new builders and parsers**

Read [1-3/USER/protocol.c](1-3/USER/protocol.c), keep existing `protocol_parse_frame()` and `protocol_build_motion()`, append these new functions:

```c
#include "protocol.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* ====== Existing functions (KEEP) ====== */
/* protocol_parse_frame() — parse $T,cls,x,y,w,h,conf#
   protocol_build_motion() — build $M,v_x,v_y,v_z#
   state_name() — return state string
   KEEP ALL EXISTING CODE, APPEND NEW FUNCTIONS BELOW */

/* ====== New: Frame type detection ====== */
FrameType_t protocol_get_type(const uint8_t *buf, uint16_t len)
{
    if (len < 4 || buf[0] != '$') return FRAME_NONE;
    switch (buf[1]) {
        case 'T': return FRAME_T;
        case 'N': return FRAME_N;
        case 'M': return FRAME_M;
        case 'O': return FRAME_O;
        case 'S': return FRAME_S;
        case 'C': return FRAME_C;
        case 'D': return FRAME_D;
        case 'E': return FRAME_E;
        default:  return FRAME_NONE;
    }
}

/* ====== New: Parse $S,bat_mv,err_code,state# ====== */
uint8_t protocol_parse_status(const uint8_t *buf, uint16_t len,
                               StatusFrame_t *s)
{
    if (!buf || !s || len < 8) return 0;
    if (buf[0] != '$' || buf[1] != 'S') return 0;

    char tmp[32];
    uint16_t n = (len - 4) < 31 ? (len - 4) : 31;
    memcpy(tmp, buf + 3, n);
    tmp[n] = '\0';

    char *tok = strtok(tmp, ",");
    if (!tok) return 0;
    s->bat_mv = (uint16_t)atoi(tok);

    tok = strtok(NULL, ",");
    if (!tok) return 0;
    s->err_code = (uint8_t)atoi(tok);

    tok = strtok(NULL, ",");
    if (!tok) return 0;
    s->track_state = (uint8_t)atoi(tok);

    return 1;
}

/* ====== New: Parse $C,cmd,param,val# ====== */
uint8_t protocol_parse_config(const uint8_t *buf, uint16_t len,
                               ConfigParam_t *param, float *val)
{
    if (!buf || !param || !val || len < 8) return 0;
    if (buf[0] != '$' || buf[1] != 'C') return 0;

    char tmp[64];
    uint16_t n = (len - 4) < 63 ? (len - 4) : 63;
    memcpy(tmp, buf + 3, n);
    tmp[n] = '\0';

    /* Parse "cmd,param,val" */
    char *cmd_str = strtok(tmp, ",");
    if (!cmd_str) return 0;

    char *param_str = strtok(NULL, ",");
    if (!param_str) return 0;

    char *val_str = strtok(NULL, ",");
    if (!val_str) return 0;

    *val = atof(val_str);

    /* Map string to ConfigParam_t */
    if      (strcmp(cmd_str, "kf") == 0 && strcmp(param_str, "q_pos") == 0)  *param = CFG_KF_Q_POS;
    else if (strcmp(cmd_str, "kf") == 0 && strcmp(param_str, "q_vel") == 0)  *param = CFG_KF_Q_VEL;
    else if (strcmp(cmd_str, "kf") == 0 && strcmp(param_str, "r_x") == 0)    *param = CFG_KF_R_X;
    else if (strcmp(cmd_str, "kf") == 0 && strcmp(param_str, "r_y") == 0)    *param = CFG_KF_R_Y;
    else if (strcmp(cmd_str, "kf") == 0 && strcmp(param_str, "ratio_far") == 0) *param = CFG_KF_RATIO_FAR;
    else if (strcmp(cmd_str, "kf") == 0 && strcmp(param_str, "ratio_near") == 0) *param = CFG_KF_RATIO_NEAR;
    else if (strcmp(cmd_str, "pid") == 0 && strcmp(param_str, "profile") == 0) *param = CFG_PID_PROFILE;
    else if (strcmp(cmd_str, "servo") == 0 && strcmp(param_str, "x_center") == 0) *param = CFG_SERVO_X_CENTER;
    else if (strcmp(cmd_str, "servo") == 0 && strcmp(param_str, "y_center") == 0) *param = CFG_SERVO_Y_CENTER;
    else if (strcmp(cmd_str, "track") == 0 && strcmp(param_str, "mode") == 0) *param = CFG_TRACK_MODE;
    else if (strcmp(cmd_str, "area") == 0 && strcmp(param_str, "ref") == 0) *param = CFG_AREA_REF;
    else if (strcmp(cmd_str, "hsv") == 0 && strcmp(param_str, "h_min") == 0) *param = CFG_HSV_H_MIN;
    else if (strcmp(cmd_str, "hsv") == 0 && strcmp(param_str, "h_max") == 0) *param = CFG_HSV_H_MAX;
    else if (strcmp(cmd_str, "hsv") == 0 && strcmp(param_str, "s_min") == 0) *param = CFG_HSV_S_MIN;
    else if (strcmp(cmd_str, "hsv") == 0 && strcmp(param_str, "s_max") == 0) *param = CFG_HSV_S_MAX;
    else if (strcmp(cmd_str, "hsv") == 0 && strcmp(param_str, "v_min") == 0) *param = CFG_HSV_V_MIN;
    else if (strcmp(cmd_str, "hsv") == 0 && strcmp(param_str, "v_max") == 0) *param = CFG_HSV_V_MAX;
    else if (strcmp(cmd_str, "sys") == 0 && strcmp(param_str, "reset") == 0) *param = CFG_SYS_RESET;
    else return 0;

    return 1;
}

/* ====== New: Build $O,v_x,v_y,v_z,rot# ====== */
uint8_t protocol_build_omni(char *buf, uint16_t buf_size,
                              int16_t v_x, int16_t v_y, int16_t v_z, int16_t rot)
{
    if (!buf || buf_size < 20) return 0;
    int n = snprintf(buf, buf_size, "$O,%d,%d,%d,%d#", v_x, v_y, v_z, rot);
    return (n > 0 && (uint16_t)n < buf_size) ? 1 : 0;
}

/* ====== New: Build $S,bat_mv,err,state# ====== */
uint8_t protocol_build_status(char *buf, uint16_t buf_size,
                               uint16_t bat_mv, uint8_t err, uint8_t state)
{
    if (!buf || buf_size < 20) return 0;
    int n = snprintf(buf, buf_size, "$S,%u,%u,%u#", bat_mv, err, state);
    return (n > 0 && (uint16_t)n < buf_size) ? 1 : 0;
}

/* ====== New: Build $C config ack ====== */
uint8_t protocol_build_config_ack(char *buf, uint16_t buf_size,
                                   ConfigParam_t param, float val)
{
    if (!buf || buf_size < 30) return 0;
    int n = snprintf(buf, buf_size, "$C,ack,%d,%.3f#", (int)param, val);
    return (n > 0 && (uint16_t)n < buf_size) ? 1 : 0;
}

/* ====== New: Build $E,code# ====== */
uint8_t protocol_build_error(char *buf, uint16_t buf_size, uint8_t code)
{
    if (!buf || buf_size < 10) return 0;
    int n = snprintf(buf, buf_size, "$E,%u#", code);
    return (n > 0 && (uint16_t)n < buf_size) ? 1 : 0;
}

/* ====== New: Build $D,msg# ====== */
uint8_t protocol_build_debug(char *buf, uint16_t buf_size, const char *msg)
{
    if (!buf || !msg || buf_size < 10) return 0;
    int n = snprintf(buf, buf_size, "$D,%s#", msg);
    return (n > 0 && (uint16_t)n < buf_size) ? 1 : 0;
}

/* ====== New: mode name helper ====== */
const char* mode_name(TrackMode_t m)
{
    switch (m) {
        case MODE_AI:      return "AI";
        case MODE_ONBOARD: return "ONBOARD";
        default:           return "?";
    }
}
```

**Important:** The existing `protocol.c` file already contains `protocol_parse_frame()`, `protocol_build_motion()`, and `state_name()`. Keep those intact — only append the new functions above. If the existing file uses different parsing conventions, adapt the new code to match.

- [ ] **Step 3: Verify compilation**

```bash
# Build via Keil IDE or arm-none-eabi-gcc
arm-none-eabi-gcc -c -mcpu=cortex-m4 -mthumb -I./USER -I./FREERTOS/inc \
  USER/protocol.c -o build/protocol.o
```

Expected: No errors (may have warnings about strtok in embedded context — acceptable).

- [ ] **Step 4: Commit**

```bash
git add -A
git commit -m "feat(s2): extend STM32 protocol — $O/$S/$C/$D/$E frame builders and parsers

Add omnidirectional motion builder ($O), status parser ($S), config command
parser ($C with 20 tunable params), error reporter ($E), and debug helper ($D).
FrameType_t enum for routing incoming frames. ConfigParam_t enum maps all
tunable parameters (KF, PID, servo, HSV, mode, area ref).

Co-Authored-By: Claude <noreply@anthropic.com>"
```

---

### Task S3.0: Create OV5640 DCMI driver — SCCB init + register table

**Files:**
- Create: `1-3/USER/ov5640.h`
- Create: `1-3/USER/ov5640.c`
- Modify: `1-3/USER/config.h` (add DCMI pins, servo reassigned to TIM2_CH1)
- Modify: `1-3/USER/stm32f4xx_it.c` (add DCMI_IRQHandler)
- Modify: `1-3/USER/servo.c` (reassign X-axis from TIM1_CH1 to TIM2_CH1)

- [ ] **Step 1: Write ov5640.h**

```c
#ifndef OV5640_H
#define OV5640_H

#include "config.h"

/* ---- OV5640 SCCB address ---- */
#define OV5640_ADDR_WRITE  0x78
#define OV5640_ADDR_READ   0x79
#define OV5640_CHIP_ID_REG 0x300A
#define OV5640_CHIP_ID_VAL 0x5640

/* ---- Resolution ---- */
typedef enum {
    OV5640_RES_QVGA = 0,   /* 320x240 */
    OV5640_RES_VGA  = 1,   /* 640x480 */
} OV5640_Res_t;

/* ---- Return codes ---- */
typedef enum {
    OV5640_OK          = 0,
    OV5640_ERR_SCCB    = 1,
    OV5640_ERR_CHIP_ID = 2,
    OV5640_ERR_DCMI    = 3,
    OV5640_ERR_DMA     = 4,
} OV5640_Err_t;

/* ---- Public API ---- */
OV5640_Err_t ov5640_init(OV5640_Res_t res);
void        ov5640_deinit(void);
uint8_t     ov5640_is_ready(void);
OV5640_Err_t ov5640_get_error(void);

/* Frame buffer access (for blob tracker) */
uint8_t* ov5640_get_frame_buffer(void);
uint16_t ov5640_get_frame_width(void);
uint16_t ov5640_get_frame_height(void);
void     ov5640_swap_buffers(void);

#endif
```

- [ ] **Step 2: Write ov5640.c — SCCB init sequence (VGA 640×480@30fps, RGB565)**

```c
#include "ov5640.h"
#include <string.h>

/* ---- SCCB soft I2C (bit-banged on PD6/PD7) ---- */
#define SCCB_SCL_SET()   GPIO_SetBits(GPIOD, GPIO_Pin_6)
#define SCCB_SCL_CLR()   GPIO_ResetBits(GPIOD, GPIO_Pin_6)
#define SCCB_SDA_SET()   GPIO_SetBits(GPIOD, GPIO_Pin_7)
#define SCCB_SDA_CLR()   GPIO_ResetBits(GPIOD, GPIO_Pin_7)
#define SCCB_SDA_READ()  GPIO_ReadInputDataBit(GPIOD, GPIO_Pin_7)

static void sccb_delay(void) {
    for (volatile int i = 0; i < 50; i++) __NOP();
}

static void sccb_start(void) {
    SCCB_SDA_SET(); sccb_delay();
    SCCB_SCL_SET(); sccb_delay();
    SCCB_SDA_CLR(); sccb_delay();
    SCCB_SCL_CLR(); sccb_delay();
}

static void sccb_stop(void) {
    SCCB_SDA_CLR(); sccb_delay();
    SCCB_SCL_SET(); sccb_delay();
    SCCB_SDA_SET(); sccb_delay();
}

static uint8_t sccb_write_byte(uint8_t data) {
    for (int i = 7; i >= 0; i--) {
        if (data & (1 << i)) SCCB_SDA_SET(); else SCCB_SDA_CLR();
        sccb_delay();
        SCCB_SCL_SET(); sccb_delay();
        SCCB_SCL_CLR(); sccb_delay();
    }
    /* Release SDA for ACK */
    SCCB_SDA_SET(); sccb_delay();
    SCCB_SCL_SET(); sccb_delay();
    uint8_t ack = SCCB_SDA_READ() ? 0 : 1;
    SCCB_SCL_CLR(); sccb_delay();
    return ack;
}

static uint8_t sccb_write_reg(uint16_t reg, uint8_t val) {
    uint8_t ack = 0;
    sccb_start();
    ack |= sccb_write_byte(OV5640_ADDR_WRITE);
    ack |= sccb_write_byte((reg >> 8) & 0xFF);
    ack |= sccb_write_byte(reg & 0xFF);
    ack |= sccb_write_byte(val);
    sccb_stop();
    return ack ? 0 : 1;
}

static uint8_t sccb_read_reg(uint16_t reg) {
    uint8_t val = 0;
    sccb_start();
    sccb_write_byte(OV5640_ADDR_WRITE);
    sccb_write_byte((reg >> 8) & 0xFF);
    sccb_write_byte(reg & 0xFF);
    sccb_stop();

    sccb_start();
    sccb_write_byte(OV5640_ADDR_READ);
    /* Read byte + NACK */
    for (int i = 7; i >= 0; i--) {
        SCCB_SCL_SET(); sccb_delay();
        if (SCCB_SDA_READ()) val |= (1 << i);
        SCCB_SCL_CLR(); sccb_delay();
    }
    SCCB_SDA_SET(); sccb_delay();
    SCCB_SCL_SET(); sccb_delay();
    SCCB_SCL_CLR(); sccb_delay();
    sccb_stop();
    return val;
}

/* ---- SCCB GPIO init ---- */
static void sccb_gpio_init(void) {
    GPIO_InitTypeDef gpio;
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOD, ENABLE);

    gpio.GPIO_Pin   = GPIO_Pin_6 | GPIO_Pin_7;
    gpio.GPIO_Mode  = GPIO_Mode_OUT;
    gpio.GPIO_OType = GPIO_OType_OD;   /* Open-drain for I2C */
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    gpio.GPIO_PuPd  = GPIO_PuPd_UP;
    GPIO_Init(GPIOD, &gpio);

    SCCB_SCL_SET();
    SCCB_SDA_SET();
}

/* ---- OV5640 register init table (key registers for VGA RGB565 30fps) ---- */
static const struct {
    uint16_t reg;
    uint8_t  val;
} ov5640_init_table[] = {
    /* System reset */
    {0x3008, 0x82},   /* Software reset */

    /* PLL config for 84MHz PCLK (VGA) */
    {0x3035, 0x11},   /* System PLL divider */
    {0x3036, 0x46},   /* PLL multiplier */
    {0x3037, 0x09},   /* System divider */
    {0x3108, 0x02},   /* PCLK root divider */

    /* IO pads */
    {0x3017, 0x7F},   /* IO drive strength */
    {0x3018, 0xFC},   /* IO drive strength */

    /* Output format: RGB565 */
    {0x4300, 0x61},   /* Format control: RGB565 */

    /* VGA 640x480 */
    {0x3800, 0x00}, {0x3801, 0x00},  /* HS */
    {0x3802, 0x00}, {0x3803, 0x04},  /* VS */
    {0x3804, 0x0A}, {0x3805, 0x3F},  /* HW  (2623) */
    {0x3806, 0x07}, {0x3807, 0x9B},  /* VH  (1947) */
    {0x3808, 0x02}, {0x3809, 0x80},  /* DVPHO = 640 */
    {0x380A, 0x01}, {0x380B, 0xE0},  /* DVPVO = 480 */
    {0x380C, 0x07}, {0x380D, 0x58},  /* HTS = 1880 */
    {0x380E, 0x01}, {0x380F, 0xF0},  /* VTS = 496 */

    /* DVP output enable */
    {0x3006, 0x43},   /* Clock enable */

    /* 50/60Hz auto-detect */
    {0x3A00, 0x38},

    /* End marker */
    {0xFFFF, 0x00}
};

/* ---- State ---- */
static uint8_t      g_ov5640_ready  = 0;
static OV5640_Err_t g_ov5640_err    = OV5640_OK;
static uint16_t     g_frame_w       = 640;
static uint16_t     g_frame_h       = 480;

/* Double-buffer for DMA */
__attribute__((aligned(4)))
static uint8_t g_frame_buf0[320 * 240 * 2];  /* 153.6KB for QVGA */
__attribute__((aligned(4)))
static uint8_t g_frame_buf1[320 * 240 * 2];
static uint8_t *g_active_buf  = g_frame_buf0;
static uint8_t *g_ready_buf   = g_frame_buf1;

/* ---- DCMI config ---- */
static void dcmi_init(OV5640_Res_t res) {
    GPIO_InitTypeDef  gpio;
    DCMI_InitTypeDef  dcmi;
    DMA_InitTypeDef   dma;
    NVIC_InitTypeDef  nvic;

    /* Enable clocks */
    RCC_AHB2PeriphClockCmd(RCC_AHB2Periph_DCMI, ENABLE);
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOA | RCC_AHB1Periph_GPIOB |
                           RCC_AHB1Periph_GPIOC, ENABLE);
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_DMA2, ENABLE);

    /* DCMI pins:
     * PC6=D0 PC7=D1 PC8=D2 PC9=D3 PC11=D4
     * PB6=D5 PB7=VSYNC PB8=D6
     * PA4=HSYNC PA6=PCLK
     */
    /* PA4 (HSYNC), PA6 (PCLK) */
    gpio.GPIO_Pin   = GPIO_Pin_4 | GPIO_Pin_6;
    gpio.GPIO_Mode  = GPIO_Mode_AF;
    gpio.GPIO_Speed = GPIO_Speed_100MHz;
    gpio.GPIO_OType = GPIO_OType_PP;
    gpio.GPIO_PuPd  = GPIO_PuPd_NOPULL;
    GPIO_Init(GPIOA, &gpio);
    GPIO_PinAFConfig(GPIOA, GPIO_PinSource4, GPIO_AF_DCMI);
    GPIO_PinAFConfig(GPIOA, GPIO_PinSource6, GPIO_AF_DCMI);

    /* PB6 (D5), PB7 (VSYNC), PB8 (D6) */
    gpio.GPIO_Pin   = GPIO_Pin_6 | GPIO_Pin_7 | GPIO_Pin_8;
    GPIO_Init(GPIOB, &gpio);
    GPIO_PinAFConfig(GPIOB, GPIO_PinSource6, GPIO_AF_DCMI);
    GPIO_PinAFConfig(GPIOB, GPIO_PinSource7, GPIO_AF_DCMI);
    GPIO_PinAFConfig(GPIOB, GPIO_PinSource8, GPIO_AF_DCMI);

    /* PC6,PC7,PC8,PC9,PC11 (D0-D4) */
    gpio.GPIO_Pin = GPIO_Pin_6 | GPIO_Pin_7 | GPIO_Pin_8 |
                    GPIO_Pin_9 | GPIO_Pin_11;
    GPIO_Init(GPIOC, &gpio);
    GPIO_PinAFConfig(GPIOC, GPIO_PinSource6,  GPIO_AF_DCMI);
    GPIO_PinAFConfig(GPIOC, GPIO_PinSource7,  GPIO_AF_DCMI);
    GPIO_PinAFConfig(GPIOC, GPIO_PinSource8,  GPIO_AF_DCMI);
    GPIO_PinAFConfig(GPIOC, GPIO_PinSource9,  GPIO_AF_DCMI);
    GPIO_PinAFConfig(GPIOC, GPIO_PinSource11, GPIO_AF_DCMI);

    /* DCMI config */
    DCMI_DeInit();
    dcmi.DCMI_CaptureMode    = DCMI_CaptureMode_Continuous;
    dcmi.DCMI_SynchroMode    = DCMI_SynchroMode_Hardware;
    dcmi.DCMI_PCKPolarity    = DCMI_PCKPolarity_Rising;
    dcmi.DCMI_VSPolarity     = DCMI_VSPolarity_High;
    dcmi.DCMI_HSPolarity     = DCMI_HSPolarity_High;
    dcmi.DCMI_CaptureRate    = DCMI_CaptureRate_All_Frame;
    dcmi.DCMI_ExtendedMode   = DCMI_ExtendedMode_8b;
    DCMI_Init(&dcmi);

    /* DMA2 Stream1 Channel1 for DCMI */
    DMA_DeInit(DMA2_Stream1);
    dma.DMA_Channel            = DMA_Channel_1;
    dma.DMA_PeripheralBaseAddr = (uint32_t)&DCMI->DR;
    dma.DMA_Memory0BaseAddr    = (uint32_t)g_frame_buf0;
    dma.DMA_DIR                = DMA_DIR_PeripheralToMemory;
    dma.DMA_BufferSize         = g_frame_w * g_frame_h * 2 / 4;  /* 32-bit transfers */
    dma.DMA_PeripheralInc      = DMA_PeripheralInc_Disable;
    dma.DMA_MemoryInc          = DMA_MemoryInc_Enable;
    dma.DMA_PeripheralDataSize = DMA_PeripheralDataSize_Word;
    dma.DMA_MemoryDataSize     = DMA_MemoryDataSize_Word;
    dma.DMA_Mode               = DMA_Mode_Circular;
    dma.DMA_Priority           = DMA_Priority_High;
    dma.DMA_FIFOMode           = DMA_FIFOMode_Enable;
    dma.DMA_FIFOThreshold      = DMA_FIFOThreshold_Full;
    dma.DMA_MemoryBurst        = DMA_MemoryBurst_Single;
    dma.DMA_PeripheralBurst    = DMA_PeripheralBurst_Single;
    DMA_Init(DMA2_Stream1, &dma);

    /* NVIC for DCMI (frame complete) */
    nvic.NVIC_IRQChannel                   = DCMI_IRQn;
    nvic.NVIC_IRQChannelPreemptionPriority  = 5;
    nvic.NVIC_IRQChannelSubPriority         = 0;
    nvic.NVIC_IRQChannelCmd                 = ENABLE;
    NVIC_Init(&nvic);

    DCMI_ITConfig(DCMI_IT_FRAME, ENABLE);
    DMA_Cmd(DMA2_Stream1, ENABLE);
    DCMI_Cmd(ENABLE);
}

/* ---- Public API ---- */
OV5640_Err_t ov5640_init(OV5640_Res_t res)
{
    uint16_t chip_id;

    /* Power sequence */
    GPIO_ResetBits(GPIOG, GPIO_Pin_9 | GPIO_Pin_10);
    for (volatile int i = 0; i < 100000; i++) __NOP();  /* ~1ms */

    GPIO_SetBits(GPIOG, GPIO_Pin_9);
    for (volatile int i = 0; i < 500000; i++) __NOP();  /* ~5ms */

    sccb_gpio_init();

    /* Read chip ID */
    uint16_t id_high = sccb_read_reg(0x300A);
    uint16_t id_low  = sccb_read_reg(0x300B);
    chip_id = (id_high << 8) | id_low;

    if (chip_id != OV5640_CHIP_ID_VAL) {
        g_ov5640_err = OV5640_ERR_CHIP_ID;
        DBG("OV5640 CHIP_ID mismatch: 0x%04X (expected 0x%04X)\r\n",
            chip_id, OV5640_CHIP_ID_VAL);
        return OV5640_ERR_CHIP_ID;
    }
    DBG("OV5640 CHIP_ID: 0x%04X OK\r\n", chip_id);

    /* Software reset */
    sccb_write_reg(0x3008, 0x82);
    for (volatile int i = 0; i < 500000; i++) __NOP();  /* ~5ms */

    /* Write register table */
    int i = 0;
    while (ov5640_init_table[i].reg != 0xFFFF) {
        if (!sccb_write_reg(ov5640_init_table[i].reg,
                            ov5640_init_table[i].val)) {
            g_ov5640_err = OV5640_ERR_SCCB;
            DBG("OV5640 SCCB write fail @ reg 0x%04X\r\n",
                ov5640_init_table[i].reg);
            return OV5640_ERR_SCCB;
        }
        i++;
    }
    DBG("OV5640 init: %d registers written\r\n", i);

    /* Set resolution */
    if (res == OV5640_RES_QVGA) {
        sccb_write_reg(0x3808, 0x01); sccb_write_reg(0x3809, 0x40);  /* 320 */
        sccb_write_reg(0x380A, 0x00); sccb_write_reg(0x380B, 0xF0);  /* 240 */
        g_frame_w = 320;
        g_frame_h = 240;
    } else {
        g_frame_w = 640;
        g_frame_h = 480;
    }

    dcmi_init(res);

    g_ov5640_ready = 1;
    g_ov5640_err  = OV5640_OK;
    return OV5640_OK;
}

void ov5640_deinit(void)
{
    DCMI_Cmd(DISABLE);
    DMA_Cmd(DMA2_Stream1, DISABLE);
    DCMI_DeInit();
    g_ov5640_ready = 0;
}

uint8_t ov5640_is_ready(void) { return g_ov5640_ready; }
OV5640_Err_t ov5640_get_error(void) { return g_ov5640_err; }

uint8_t* ov5640_get_frame_buffer(void) { return g_ready_buf; }
uint16_t ov5640_get_frame_width(void) { return g_frame_w; }
uint16_t ov5640_get_frame_height(void) { return g_frame_h; }

void ov5640_swap_buffers(void)
{
    uint8_t *tmp = g_active_buf;
    g_active_buf = g_ready_buf;
    g_ready_buf = tmp;
}
```

- [ ] **Step 3: Add DCMI_IRQHandler to stm32f4xx_it.c**

Read [1-3/USER/stm32f4xx_it.c](1-3/USER/stm32f4xx_it.c), append before end of file:

```c
/* DCMI frame complete interrupt */
void DCMI_IRQHandler(void)
{
    if (DCMI_GetITStatus(DCMI_IT_FRAME) != RESET) {
        DCMI_ClearITPendingBit(DCMI_IT_FRAME);
        ov5640_swap_buffers();
    }
}
```

- [ ] **Step 4: Update config.h — add OV5640/DCMI pin definitions**

Read [1-3/USER/config.h](1-3/USER/config.h), append before `#endif`:

```c
/* ====== OV5640 DCMI 引脚定义 ====== */
#define OV5640_SCL_PORT     GPIOD
#define OV5640_SCL_PIN      GPIO_Pin_6      /* PD6 SCCB SCL */
#define OV5640_SDA_PORT     GPIOD
#define OV5640_SDA_PIN      GPIO_Pin_7      /* PD7 SCCB SDA */
#define OV5640_RST_PORT     GPIOG
#define OV5640_RST_PIN      GPIO_Pin_9      /* PG9 复位 */
#define OV5640_PWDN_PORT    GPIOG
#define OV5640_PWDN_PIN     GPIO_Pin_10     /* PG10 掉电 */

/* ====== 舵机引脚重分配 (避免与OV5640 XCLK PA8冲突) ====== */
/* X轴改到TIM2_CH1 (PA0), Y轴保持TIM1_CH2 (PE11) */
#define SERVO_X_TIM         TIM2
#define SERVO_X_CH          TIM_Channel_1
#define SERVO_X_GPIO        GPIOA
#define SERVO_X_PIN         GPIO_Pin_0
/* Y轴不变 */
#define SERVO_Y_TIM         TIM1
#define SERVO_Y_CH          TIM_Channel_2
#define SERVO_Y_GPIO        GPIOE
#define SERVO_Y_PIN         GPIO_Pin_11

/* ====== 追踪模式 ====== */
typedef enum {
    TRACK_MODE_AI      = 0,
    TRACK_MODE_ONBOARD = 1
} TrackModeConfig_t;

/* ====== HSV色块检测阈值 (默认绿色昆虫) ====== */
#define HSV_H_MIN_DEFAULT   30
#define HSV_H_MAX_DEFAULT   90
#define HSV_S_MIN_DEFAULT   80
#define HSV_S_MAX_DEFAULT   255
#define HSV_V_MIN_DEFAULT   50
#define HSV_V_MAX_DEFAULT   255
#define MOTION_THRESHOLD    25
#define MOTION_MIN_AREA     50

/* ====== 协同阈值 ====== */
#define GIMBAL_DEADBAND_PX  60    /* ±60px内纯云台 */
#define GIMBAL_EDGE_PX      100   /* ±100px外全向协同 */
#define COOP_ROT_SPEED      200   /* 协同旋转速度 */
#define COOP_LAT_SPEED      200   /* 协同横向速度 */
```

- [ ] **Step 5: Reassign servo to TIM2_CH1 — update servo.c**

Read [1-3/USER/servo.c](1-3/USER/servo.c), modify timer init:

- Add `RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM2, ENABLE)` (TIM2 is on APB1)
- Add TIM2 CH1 PWM init function at PA0 (AF mode AF1 for TIM2)
- In `servo_set_x()`, write to `TIM2->CCR1` instead of `TIM1->CCR1`
- TIM2 uses same prescaler (83) and ARR (19999) as TIM1 since both clocks are 84MHz on STM32F407

```c
/* In servo_init(), after existing TIM1 init for Y axis, add: */
static void servo_tim2_init(void)
{
    GPIO_InitTypeDef gpio;
    TIM_TimeBaseInitTypeDef tim;
    TIM_OCInitTypeDef oc;

    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM2, ENABLE);
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOA, ENABLE);

    /* PA0 = TIM2_CH1 */
    gpio.GPIO_Pin   = GPIO_Pin_0;
    gpio.GPIO_Mode  = GPIO_Mode_AF;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    gpio.GPIO_OType = GPIO_OType_PP;
    gpio.GPIO_PuPd  = GPIO_PuPd_NOPULL;
    GPIO_Init(GPIOA, &gpio);
    GPIO_PinAFConfig(GPIOA, GPIO_PinSource0, GPIO_AF_TIM2);

    /* Time base: 84MHz/(83+1)=1MHz, 20000-1=20ms period */
    tim.TIM_Prescaler         = 83;
    tim.TIM_Period            = 19999;
    tim.TIM_CounterMode       = TIM_CounterMode_Up;
    tim.TIM_ClockDivision     = TIM_CKD_DIV1;
    TIM_TimeBaseInit(TIM2, &tim);

    /* CH1 PWM */
    oc.TIM_OCMode      = TIM_OCMode_PWM1;
    oc.TIM_OutputState = TIM_OutputState_Enable;
    oc.TIM_Pulse       = SERVO_CENTER_US;
    oc.TIM_OCPolarity  = TIM_OCPolarity_High;
    TIM_OC1Init(TIM2, &oc);
    TIM_OC1PreloadConfig(TIM2, TIM_OCPreload_Enable);

    TIM_ARRPreloadConfig(TIM2, ENABLE);
    TIM_Cmd(TIM2, ENABLE);
}
```

- [ ] **Step 6: Commit**

```bash
git add -A
git commit -m "feat(s3): add OV5640 DCMI driver with SCCB init and DMA double-buffer

New ov5640.c/h: bit-banged SCCB (I2C-like), register init table for VGA/QVGA
RGB565 @30fps, DCMI+DMA2 Stream1 config with double-buffer ping-pong.
Servo X-axis reassigned from TIM1_CH1(PA8) to TIM2_CH1(PA0) to resolve
XCLK conflict. config.h extended with DCMI pin map, HSV defaults, and
cooperative movement thresholds.

Co-Authored-By: Claude <noreply@anthropic.com>"
```

---

### Task S4.0: Create blob_tracker — HSV color blob + frame-diff motion detection

**Files:**
- Create: `1-3/USER/blob_tracker.h`
- Create: `1-3/USER/blob_tracker.c`

- [ ] **Step 1: Write blob_tracker.h**

```c
#ifndef BLOB_TRACKER_H
#define BLOB_TRACKER_H

#include "config.h"
#include "protocol.h"  /* for Detection_t */

typedef struct {
    uint8_t h_min, h_max;
    uint8_t s_min, s_max;
    uint8_t v_min, v_max;
    uint8_t motion_thresh;
    uint16_t motion_min_area;
} BlobConfig_t;

void blob_tracker_init(const BlobConfig_t *cfg);
void blob_tracker_set_config(const BlobConfig_t *cfg);
uint8_t blob_tracker_process(const uint8_t *frame, uint16_t w, uint16_t h,
                              Detection_t *det);
uint8_t blob_tracker_is_ready(void);

#endif
```

- [ ] **Step 2: Write blob_tracker.c**

```c
#include "blob_tracker.h"
#include <string.h>

static BlobConfig_t g_cfg;
static uint8_t      g_ready = 0;

/* Previous frame luma for motion detection */
static uint8_t g_prev_luma[320 * 240];
static uint16_t g_prev_w = 0, g_prev_h = 0;

void blob_tracker_init(const BlobConfig_t *cfg)
{
    if (cfg) memcpy(&g_cfg, cfg, sizeof(BlobConfig_t));
    memset(g_prev_luma, 0, sizeof(g_prev_luma));
    g_prev_w = 0;
    g_prev_h = 0;
    g_ready = 1;
}

void blob_tracker_set_config(const BlobConfig_t *cfg)
{
    if (cfg) memcpy(&g_cfg, cfg, sizeof(BlobConfig_t));
}

uint8_t blob_tracker_is_ready(void) { return g_ready; }

/* Fast RGB565 → HSV. Returns 0-255 per channel */
static void rgb565_to_hsv(uint16_t rgb, uint8_t *h, uint8_t *s, uint8_t *v)
{
    int32_t r = ((rgb >> 11) & 0x1F) * 255 / 31;
    int32_t g = ((rgb >> 5)  & 0x3F) * 255 / 63;
    int32_t b = (rgb & 0x1F) * 255 / 31;

    int32_t max = r, min = r;
    if (g > max) max = g; if (b > max) max = b;
    if (g < min) min = g; if (b < min) min = b;
    int32_t delta = max - min;

    *v = (uint8_t)max;
    if (delta == 0) { *h = 0; *s = 0; return; }

    *s = (uint8_t)(delta * 255 / max);

    int32_t hue;
    if (max == r)      hue = 60 * (g - b) / delta;
    else if (max == g) hue = 60 * (b - r) / delta + 120;
    else               hue = 60 * (r - g) / delta + 240;

    if (hue < 0) hue += 360;
    *h = (uint8_t)(hue * 255 / 360);
}

/* Extract luma from RGB565 */
static uint8_t rgb565_to_luma(uint16_t rgb)
{
    int32_t r = ((rgb >> 11) & 0x1F) * 255 / 31;
    int32_t g = ((rgb >> 5)  & 0x3F) * 255 / 63;
    int32_t b = (rgb & 0x1F) * 255 / 31;
    return (uint8_t)((299 * r + 587 * g + 114 * b) / 1000);
}

/*
 * Row-wise blob detection — no full-frame mask allocation.
 * Combines color AND motion for each pixel.
 * Returns 1 if a valid blob found, fills Detection_t.
 */
uint8_t blob_tracker_process(const uint8_t *frame, uint16_t w, uint16_t h,
                              Detection_t *det)
{
    if (!frame || !det || !g_ready) return 0;
    det->valid = 0;

    uint32_t best_area = 0;
    uint16_t best_cx = 0, best_cy = 0, best_w = 0, best_h = 0;
    uint16_t cur_min_x, cur_min_y, cur_max_x, cur_max_y;
    uint32_t cur_count = 0;
    uint8_t in_blob = 0;

    for (uint16_t y = 0; y < h; y++) {
        in_blob = 0;
        for (uint16_t x = 0; x < w; x++) {
            uint16_t rgb = ((uint16_t*)frame)[y * w + x];
            uint8_t hsv_h, hsv_s, hsv_v;
            rgb565_to_hsv(rgb, &hsv_h, &hsv_s, &hsv_v);

            uint8_t color_match = (hsv_h >= g_cfg.h_min && hsv_h <= g_cfg.h_max &&
                                   hsv_s >= g_cfg.s_min && hsv_s <= g_cfg.s_max &&
                                   hsv_v >= g_cfg.v_min && hsv_v <= g_cfg.v_max);

            uint8_t motion_match = 0;
            if (g_prev_w == w && g_prev_h == h) {
                uint8_t luma   = rgb565_to_luma(rgb);
                uint8_t prev_l = g_prev_luma[y * w + x];
                int diff = (int)luma - (int)prev_l;
                if (diff < 0) diff = -diff;
                motion_match = (diff > g_cfg.motion_thresh);
            }

            uint8_t is_target = color_match && motion_match;

            if (is_target) {
                if (!in_blob) {
                    in_blob = 1;
                    cur_min_x = x; cur_min_y = y;
                    cur_max_x = x; cur_max_y = y;
                    cur_count = 1;
                } else {
                    if (x < cur_min_x) cur_min_x = x;
                    if (x > cur_max_x) cur_max_x = x;
                    cur_max_y = y;
                    cur_count++;
                }
            } else {
                if (in_blob) {
                    in_blob = 0;
                    if (cur_count > g_cfg.motion_min_area &&
                        cur_count > best_area) {
                        best_area = cur_count;
                        best_cx = (cur_min_x + cur_max_x) / 2;
                        best_cy = (cur_min_y + cur_max_y) / 2;
                        best_w  = cur_max_x - cur_min_x + 1;
                        best_h  = cur_max_y - cur_min_y + 1;
                    }
                }
            }
        }
        if (in_blob) {
            if (cur_count > g_cfg.motion_min_area &&
                cur_count > best_area) {
                best_area = cur_count;
                best_cx = (cur_min_x + cur_max_x) / 2;
                best_cy = (cur_min_y + cur_max_y) / 2;
                best_w  = cur_max_x - cur_min_x + 1;
                best_h  = cur_max_y - cur_min_y + 1;
            }
            in_blob = 0;
            cur_count = 0;
        }
    }

    /* Save luma for next frame */
    if (w * h <= sizeof(g_prev_luma)) {
        for (uint32_t i = 0; i < (uint32_t)w * h; i++) {
            g_prev_luma[i] = rgb565_to_luma(((uint16_t*)frame)[i]);
        }
        g_prev_w = w; g_prev_h = h;
    }

    if (best_area > g_cfg.motion_min_area) {
        det->valid = 1;
        det->cls   = 0;
        det->x     = best_cx;
        det->y     = best_cy;
        det->w     = best_w;
        det->h     = best_h;
        det->conf  = 70;
        return 1;
    }
    return 0;
}
```

- [ ] **Step 3: Commit**

```bash
git add -A
git commit -m "feat(s4): add blob_tracker — HSV color blob + frame-diff motion detection

New blob_tracker.c/h: RGB565→HSV inline conversion, color threshold
segmentation, frame-difference motion detection, row-wise connected
components blob finder. Operates on QVGA (320x240) to fit STM32F407
192KB SRAM. Combined color+motion filter reduces false positives.

Co-Authored-By: Claude <noreply@anthropic.com>"
```

---

### Task S5.0: Dual-mode switch + tracker adaptation + cooperative decision matrix

**Files:**
- Modify: `1-3/USER/tracker.h`
- Modify: `1-3/USER/tracker.c`
- Modify: `1-3/USER/main.c`

- [ ] **Step 1: Extend tracker.h — add mode and cooperative fields**

Read [1-3/USER/tracker.h](1-3/USER/tracker.h), replace with:

```c
#ifndef TRACKER_H
#define TRACKER_H

#include "config.h"
#include "kalman.h"
#include "pid.h"
#include "protocol.h"

typedef struct {
    Kalman2D_t    kf;
    PID_t         pid_x;
    PID_t         pid_y;
    TrackState_t  state;
    TrackState_t  last_sent_state;
    Detection_t   last_det;
    uint32_t      last_det_ms;
    uint32_t      last_motion_ms;
    int16_t       servo_x_us;
    int16_t       servo_y_us;
    uint8_t       frame_confirm_cnt;
    uint8_t       last_cls;
    float         area_ratio;

    /* v2.0 additions */
    TrackModeConfig_t mode;
    uint32_t          mode_fail_ms;
    uint8_t           pid_profile;
    float             ref_area;
    float             ratio_far;
    float             ratio_near;
} Tracker_t;

void tracker_init(Tracker_t *t);
void tracker_set_mode(Tracker_t *t, TrackModeConfig_t mode);
void tracker_set_pid_profile(Tracker_t *t, uint8_t profile);
void tracker_update(Tracker_t *t, const Detection_t *det, uint32_t now_ms,
                    char *motion_buf, uint16_t buf_size);
void tracker_emergency_stop(Tracker_t *t, char *motion_buf, uint16_t buf_size);

#endif
```

- [ ] **Step 2: Rewrite tracker.c — dual-mode, cooperative decision matrix, PID profile switching**

Replace [1-3/USER/tracker.c](1-3/USER/tracker.c) entirely:

```c
#include "tracker.h"
#include "servo.h"
#include "uart_bridge.h"

/* PID profile table [3 profiles][6 params] */
static const float pid_profiles[3][6] = {
    /* Kp_x,  Ki_x,  Kd_x,  Kp_y,  Ki_y,  Kd_y  */
    {  0.4f, 0.01f, 0.15f, 0.3f, 0.005f, 0.1f  },  /* 0=Soft */
    {  0.8f, 0.02f, 0.30f, 0.6f, 0.01f,  0.2f  },  /* 1=Normal */
    {  1.2f, 0.03f, 0.40f, 0.9f, 0.02f,  0.3f  },  /* 2=Fast */
};

void tracker_init(Tracker_t *t)
{
    kf_init(&t->kf);
    uint8_t p = 1;
    pid_init(&t->pid_x, pid_profiles[p][0], pid_profiles[p][1], pid_profiles[p][2],
             PID_X_IMAX, PID_X_IMIN, PID_DEADBAND_PX);
    pid_init(&t->pid_y, pid_profiles[p][3], pid_profiles[p][4], pid_profiles[p][5],
             PID_Y_IMAX, PID_Y_IMIN, PID_DEADBAND_PX);
    t->pid_profile = p;
    t->state             = STATE_IDLE;
    t->last_sent_state   = STATE_IDLE;
    t->last_det_ms       = 0;
    t->last_motion_ms    = 0;
    t->servo_x_us        = SERVO_CENTER_US;
    t->servo_y_us        = SERVO_CENTER_US;
    t->frame_confirm_cnt = 0;
    t->last_cls          = 0xFF;
    t->area_ratio        = 1.0f;
    t->mode              = TRACK_MODE_AI;
    t->mode_fail_ms      = 0;
    t->ref_area          = REF_AREA;
    t->ratio_far         = AREA_RATIO_FAR;
    t->ratio_near        = AREA_RATIO_NEAR;
    servo_center();
}

void tracker_set_mode(Tracker_t *t, TrackModeConfig_t mode)
{
    t->mode = mode;
    t->mode_fail_ms = 0;
    t->frame_confirm_cnt = 0;
    kf_reset(&t->kf);
    DBG("Tracker mode switched to %s\r\n",
        mode == TRACK_MODE_AI ? "AI" : "ONBOARD");
}

void tracker_set_pid_profile(Tracker_t *t, uint8_t profile)
{
    if (profile > 2) return;
    pid_set_gains(&t->pid_x, pid_profiles[profile][0],
                  pid_profiles[profile][1], pid_profiles[profile][2]);
    pid_set_gains(&t->pid_y, pid_profiles[profile][3],
                  pid_profiles[profile][4], pid_profiles[profile][5]);
    t->pid_profile = profile;
    DBG("PID profile switched to %d\r\n", profile);
}

void tracker_emergency_stop(Tracker_t *t, char *motion_buf, uint16_t buf_size)
{
    tracker_init(t);
    protocol_build_omni(motion_buf, buf_size, 0, 0, 0, 0);
    uart1_send_string(motion_buf);
    DBG("EMERGENCY STOP\r\n");
}

/*
 * Cooperative decision matrix from spec §4.4
 */
static void build_coop_command(char *buf, uint16_t buf_size,
                                TrackState_t state, int16_t dx)
{
    int16_t vx = 0, vy = 0, rot = 0;
    int16_t adx = (dx < 0) ? -dx : dx;
    uint8_t edge = (adx > GIMBAL_EDGE_PX) ? 1 : 0;

    switch (state) {
    case STATE_IN_RANGE:
        if (adx > GIMBAL_DEADBAND_PX) {
            rot = (dx > 0) ? COOP_ROT_SPEED : -COOP_ROT_SPEED;
            if (edge) vy = (dx > 0) ? COOP_LAT_SPEED : -COOP_LAT_SPEED;
        }
        break;
    case STATE_APPROACH:
        vx = FORWARD_SPEED;
        if (adx > GIMBAL_DEADBAND_PX) rot = COOP_ROT_SPEED;
        if (edge) vy = COOP_LAT_SPEED;
        break;
    case STATE_RETREAT:
        vx = -RETREAT_SPEED;
        if (adx > GIMBAL_DEADBAND_PX) rot = -COOP_ROT_SPEED;
        if (edge) vy = -COOP_LAT_SPEED;
        break;
    default: break;
    }
    protocol_build_omni(buf, buf_size, vx, vy, 0, rot);
}

void tracker_update(Tracker_t *t, const Detection_t *det, uint32_t now_ms,
                    char *motion_buf, uint16_t buf_size)
{
    float area, ratio;
    int16_t dx_raw;

    /* Timeout / no-data */
    if (!det->valid) {
        if (t->mode == TRACK_MODE_AI && t->mode_fail_ms == 0)
            t->mode_fail_ms = now_ms;
        if (t->mode == TRACK_MODE_AI &&
            (now_ms - t->mode_fail_ms) > 3000) {
            DBG("AI timeout — fallback to ONBOARD\r\n");
            tracker_set_mode(t, TRACK_MODE_ONBOARD);
        }
        if (t->state != STATE_IDLE &&
            (now_ms - t->last_det_ms) > TARGET_TIMEOUT_MS) {
            t->state = STATE_IDLE;
            t->frame_confirm_cnt = 0;
            kf_reset(&t->kf);
            pid_reset(&t->pid_x);
            pid_reset(&t->pid_y);
            servo_center();
            LED_OFF();
        }
        protocol_build_omni(motion_buf, buf_size, 0, 0, 0, 0);
        return;
    }
    t->mode_fail_ms = 0;

    /* Frame confirmation */
    if (det->cls != t->last_cls) {
        t->frame_confirm_cnt = 0;
        t->last_cls = det->cls;
    }
    if (!t->kf.ready) {
        t->frame_confirm_cnt++;
        if (t->frame_confirm_cnt < KF_INIT_FRAMES) {
            t->last_det_ms = now_ms;
            memcpy(&t->last_det, det, sizeof(Detection_t));
            return;
        }
    }

    /* Kalman predict + update */
    kf_predict(&t->kf, KF_DT);
    kf_update(&t->kf, (float)det->x, (float)det->y);
    float kx = kf_get_x(&t->kf);
    float ky = kf_get_y(&t->kf);

    /* PID for gimbal */
    float out_x = pid_calc(&t->pid_x, kx - IMG_CENTER_X);
    float out_y = pid_calc(&t->pid_y, ky - IMG_CENTER_Y);
    t->servo_x_us = (int16_t)(SERVO_CENTER_US + out_x);
    t->servo_y_us = (int16_t)(SERVO_CENTER_US + out_y);
    servo_set_x(t->servo_x_us);
    servo_set_y(t->servo_y_us);

    /* KF divergence check */
    float *P = t->kf.P;
    if (P[0] > 5000.0f || P[5] > 5000.0f) {
        DBG("KF divergence detected — reset\r\n");
        kf_reset(&t->kf);
        t->frame_confirm_cnt = 0;
    }

    /* Distance estimation */
    area  = (float)(det->w * det->h);
    ratio = area / t->ref_area;
    t->area_ratio = ratio;

    /* State machine with hysteresis */
    switch (t->state) {
    case STATE_IDLE:     t->state = STATE_TRACKING; LED_ON(); break;
    case STATE_TRACKING:
        if (ratio < t->ratio_far)      t->state = STATE_APPROACH;
        else if (ratio > t->ratio_near) t->state = STATE_RETREAT;
        else                           t->state = STATE_IN_RANGE;
        break;
    case STATE_APPROACH:
        if (ratio > (t->ratio_far + AREA_HYST_DOWN)) t->state = STATE_IN_RANGE;
        break;
    case STATE_IN_RANGE:
        if (ratio < (t->ratio_far - AREA_HYST_DOWN))  t->state = STATE_APPROACH;
        else if (ratio > (t->ratio_near + AREA_HYST_DOWN)) t->state = STATE_RETREAT;
        break;
    case STATE_RETREAT:
        if (ratio < (t->ratio_near - AREA_HYST_DOWN)) t->state = STATE_IN_RANGE;
        break;
    }

    /* Cooperative motion command @ 10Hz */
    dx_raw = (int16_t)(kx - IMG_CENTER_X);
    if (t->state != t->last_sent_state ||
        (now_ms - t->last_motion_ms) >= 100) {
        build_coop_command(motion_buf, buf_size, t->state, dx_raw);
        t->last_sent_state = t->state;
        t->last_motion_ms = now_ms;
    } else {
        motion_buf[0] = '\0';
    }

    memcpy(&t->last_det, det, sizeof(Detection_t));
    t->last_det_ms = now_ms;
}
```

- [ ] **Step 3: Update main.c — integrate dual-mode dispatch, config handler, OV5640, blob_tracker, watchdog**

Replace [1-3/USER/main.c](1-3/USER/main.c) with complete implementation. Key new sections:

**New includes + globals:**
```c
#include "config.h"
#include "uart_bridge.h"
#include "servo.h"
#include "tracker.h"
#include "protocol.h"
#include "ov5640.h"
#include "blob_tracker.h"
#include "watchdog.h"
#include "error.h"
#include "FreeRTOS.h"
#include "task.h"

#define TRACK_TASK_STACK    4096
#define TRACK_TASK_PRIO     (tskIDLE_PRIORITY + 3)

static Tracker_t g_tracker;
static char     g_rx_line[UART_RX_BUF_SIZE];
static uint16_t g_rx_idx = 0;
static char     g_tx_buf[UART_TX_BUF_SIZE];
static char     g_cfg_buf[64];
```

**Config handler (new function):**
```c
static void handle_config(Tracker_t *t, const uint8_t *buf, uint16_t len)
{
    ConfigParam_t param;
    float val;
    if (!protocol_parse_config(buf, len, &param, &val)) return;

    switch (param) {
    case CFG_KF_Q_POS:   kf_set_q_pos(&t->kf, val); break;
    case CFG_KF_R_X:     kf_set_r(&t->kf, val, t->kf.R[3]); break;
    case CFG_KF_R_Y:     kf_set_r(&t->kf, t->kf.R[0], val); break;
    case CFG_PID_PROFILE: tracker_set_pid_profile(t, (uint8_t)val); break;
    case CFG_SERVO_X_CENTER: servo_set_center_x((int16_t)val); break;
    case CFG_SERVO_Y_CENTER: servo_set_center_y((int16_t)val); break;
    case CFG_TRACK_MODE:
        tracker_set_mode(t, (val == 0.0f) ? TRACK_MODE_AI : TRACK_MODE_ONBOARD);
        break;
    case CFG_AREA_REF:   t->ref_area = val; break;
    case CFG_SYS_RESET:  NVIC_SystemReset(); break;
    default: break;
    }
    protocol_build_config_ack(g_cfg_buf, sizeof(g_cfg_buf), param, val);
    uart1_send_string(g_cfg_buf);
}
```

**tracker_task() key sections:**

```c
static void tracker_task(void *arg)
{
    TickType_t last_wake = xTaskGetTickCount();
    uint32_t now_ms = 0, key_press_start = 0, last_error_ms = 0;

    tracker_init(&g_tracker);
    memset(g_rx_line, 0, sizeof(g_rx_line));
    memset(g_tx_buf, 0, sizeof(g_tx_buf));

    /* Init OV5640 (onboard fallback) */
    OV5640_Err_t ov_err = ov5640_init(OV5640_RES_QVGA);
    error_set(ERROR_GROUP_OV5640, (uint8_t)ov_err);

    /* Init blob tracker */
    BlobConfig_t blob_cfg = {
        .h_min = HSV_H_MIN_DEFAULT, .h_max = HSV_H_MAX_DEFAULT,
        .s_min = HSV_S_MIN_DEFAULT, .s_max = HSV_S_MAX_DEFAULT,
        .v_min = HSV_V_MIN_DEFAULT, .v_max = HSV_V_MAX_DEFAULT,
        .motion_thresh = MOTION_THRESHOLD,
        .motion_min_area = MOTION_MIN_AREA
    };
    blob_tracker_init(&blob_cfg);

    /* Init watchdog */
    watchdog_init(10);

    /* 3-blink startup */
    for (int i = 0; i < 3; i++) {
        LED_ON();  vTaskDelay(pdMS_TO_TICKS(100));
        LED_OFF(); vTaskDelay(pdMS_TO_TICKS(100));
    }
    DBG("=== Insect Tracker v2.0 Ready ===\r\n");
    DBG("Mode: %s  PID: %d\r\n", mode_name(g_tracker.mode), g_tracker.pid_profile);

    while (1) {
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(SYSTICK_PERIOD_MS));
        now_ms = xTaskGetTickCount();
        watchdog_feed();

        /* ---- Mode-specific detection ---- */
        Detection_t det;
        det.valid = 0;

        if (g_tracker.mode == TRACK_MODE_AI) {
            /* AI mode: read UART2 $T frames */
            while (uart2_rx_available()) {
                uint8_t ch = uart2_read_byte();
                if (g_rx_idx < UART_RX_BUF_SIZE - 1)
                    g_rx_line[g_rx_idx++] = ch;
                if (ch == '#') {
                    g_rx_line[g_rx_idx] = '\0';
                    FrameType_t ftype = protocol_get_type(
                        (uint8_t*)g_rx_line, g_rx_idx);
                    if (ftype == FRAME_C)
                        handle_config(&g_tracker, (uint8_t*)g_rx_line, g_rx_idx);
                    else
                        protocol_parse_frame((uint8_t*)g_rx_line, g_rx_idx, &det);
                    g_rx_idx = 0;
                }
                if (g_rx_line[0] != '$') g_rx_idx = 0;
            }
        } else {
            /* Onboard mode: process OV5640 frame */
            if (ov5640_is_ready()) {
                uint8_t *frame = ov5640_get_frame_buffer();
                blob_tracker_process(frame,
                    ov5640_get_frame_width(), ov5640_get_frame_height(), &det);
            }
        }

        /* Update tracker — produces $O motion command */
        tracker_update(&g_tracker, &det, now_ms, g_tx_buf, sizeof(g_tx_buf));
        if (g_tx_buf[0] == '$') uart1_send_string(g_tx_buf);

        /* Key: long-press (>3s) = mode toggle, short-press = emergency stop */
        /* ... (key logic per design doc) ... */

        /* Error reporting every 500ms */
        if ((now_ms - last_error_ms) >= 500) {
            last_error_ms = now_ms;
            uint8_t err = error_get_current();
            if (err != 0) {
                protocol_build_error(g_tx_buf, sizeof(g_tx_buf), err);
                uart1_send_string(g_tx_buf);
            }
        }

        /* LED: error pattern or normal state heartbeat */
        /* ... (LED logic with error priority per S6.0 Step 3) ... */
    }
}
```

**main():**
```c
int main(void)
{
    SystemInit();
    led_init();
    key_init();
    servo_init();
    uart1_init(UART1_BAUDRATE);
    uart2_init(UART2_BAUDRATE);
    error_init();
    error_set(ERROR_GROUP_SYSTEM, 0x01);  /* System boot OK */
    xTaskCreate(tracker_task, "tracker", TRACK_TASK_STACK, NULL,
                TRACK_TASK_PRIO, NULL);
    vTaskStartScheduler();
    while (1);
}
```

The key and LED logic subsections from the earlier design phase should be copied verbatim into the task body (see spec document §5.0 and §6.0 for exact code).

- [ ] **Step 4: Add missing API stubs to kalman.h/pid.h**

Verify these declarations exist in kalman.h:
```c
void kf_set_q_pos(Kalman2D_t *kf, float q_pos);
void kf_set_r(Kalman2D_t *kf, float r_x, float r_y);
float kf_get_x(const Kalman2D_t *kf);
float kf_get_y(const Kalman2D_t *kf);
void kf_reset(Kalman2D_t *kf);
```

Verify these declarations exist in pid.h:
```c
void pid_set_gains(PID_t *pid, float kp, float ki, float kd);
void pid_reset(PID_t *pid);
```

If missing, add minimal implementations to the corresponding .c files.

- [ ] **Step 5: Commit**

```bash
git add -A
git commit -m "feat(s5): dual-mode switch, cooperative decision matrix, config handler

Tracker now supports AI (UART YOLO) and ONBOARD (OV5640 blob) modes with
auto-fallback on AI timeout. Cooperative decision matrix maps state+offset
to omnidirectional $O commands. $C config handler wired to live KF/PID/servo/
mode tuning. Main loop handles long-press mode switch, short-press emergency
stop, and periodic error reporting.

Co-Authored-By: Claude <noreply@anthropic.com>"
```

---

### Task S6.0: Safety system — watchdog, error codes, POST

**Files:**
- Create: `1-3/USER/watchdog.h`
- Create: `1-3/USER/watchdog.c`
- Create: `1-3/USER/error.h`
- Create: `1-3/USER/error.c`

- [ ] **Step 1: Write watchdog.h and watchdog.c**

`watchdog.h`:
```c
#ifndef WATCHDOG_H
#define WATCHDOG_H
#include "config.h"
void watchdog_init(uint32_t timeout_ms);
void watchdog_feed(void);
uint8_t watchdog_did_reset(void);
#endif
```

`watchdog.c`:
```c
#include "watchdog.h"
static uint8_t g_wdog_reset_flag = 0;

void watchdog_init(uint32_t timeout_ms)
{
    if (RCC_GetFlagStatus(RCC_FLAG_IWDGRST) != RESET) {
        g_wdog_reset_flag = 1; RCC_ClearFlag();
    }
    RCC_LSICmd(ENABLE);
    while (RCC_GetFlagStatus(RCC_FLAG_LSIRDY) == RESET);
    IWDG_WriteAccessCmd(IWDG_WriteAccess_Enable);
    IWDG_SetPrescaler(IWDG_Prescaler_32);
    IWDG_SetReload((uint16_t)((uint32_t)timeout_ms * 39));
    IWDG_ReloadCounter();
    IWDG_Enable();
}

void watchdog_feed(void) { IWDG_ReloadCounter(); }
uint8_t watchdog_did_reset(void) { return g_wdog_reset_flag; }
```

- [ ] **Step 2: Write error.h and error.c**

`error.h` — error group constants, `error_init/set/clear/get_current/led_flash` API.
`error.c` — full implementation:

```c
#include "error.h"

static uint8_t g_error_groups[5] = {0};
static uint8_t g_current_error = 0;

void error_init(void)
{
    for (int i = 0; i < 5; i++) g_error_groups[i] = 0;
    g_current_error = 0;
}

void error_set(uint8_t group, uint8_t code)
{
    uint8_t idx = group >> 4;
    if (idx > 4) return;
    g_error_groups[idx] = code;
    for (int i = 0; i < 5; i++) {
        if (g_error_groups[i] != 0) {
            g_current_error = (uint8_t)(i * 16) | g_error_groups[i];
            return;
        }
    }
    g_current_error = 0;
}

void error_clear(uint8_t group)
{
    uint8_t idx = group >> 4;
    if (idx > 4) return;
    g_error_groups[idx] = 0;
    for (int i = 0; i < 5; i++) {
        if (g_error_groups[i] != 0) {
            g_current_error = (uint8_t)(i * 16) | g_error_groups[i];
            return;
        }
    }
    g_current_error = 0;
}

uint8_t error_get_current(void) { return g_current_error; }

/* LED flash implemented in main.c — non-blocking state machine */
void error_led_flash(void) { /* see main.c LED section */ }
```

- [ ] **Step 3: Add error LED pattern to main.c**

In `tracker_task()` LED heartbeat, add error-check before normal state LED:
```c
uint8_t active_err = error_get_current();
if (active_err != 0) {
    uint8_t grp = (active_err >> 4) & 0x0F;
    uint32_t phase = now_ms % 2000;
    if (phase < (uint32_t)(grp + 1) * 200 && (phase % 200) < 100)
        LED_ON(); else LED_OFF();
} else {
    /* normal state LED */
}
```

- [ ] **Step 4: Commit**

```bash
git add -A
git commit -m "feat(s6): add watchdog (IWDG), error code system, and POST

New watchdog.c: IWDG with configurable timeout feed, reset-flag detection.
New error.c: 5-group priority-based error registry with LED flash encoding.
POST sets SYSTEM_OK on boot. $E frames emitted every 500ms when errors active.

Co-Authored-By: Claude <noreply@anthropic.com>"
```

---

### Task S7.0: Update Python tool — $O monitor mode + $S heartbeat display

**Files:**
- Modify: `tools/insect_tracker.py`

- [ ] **Step 1: Add --monitor mode**

Add `--monitor` flag to argparse. Add `monitor_loop()` method that reads and displays `$S`, `$E`, `$D` frames from STM32 UART. If `--monitor` is set, call `tracker.monitor_loop()` instead of `tracker.run()`.

- [ ] **Step 2: Add send_motion() helper**

```python
def send_motion(self, v_x, v_y, rot):
    """Send $O omnidirectional motion command (for direct test)."""
    if not self.serial: return
    frame = f"$O,{v_x},{v_y},0,{rot}#"
    self.serial.write(frame.encode())
    self.serial.flush()
    print(f"[TX-MOTION] {frame}")
```

- [ ] **Step 3: Commit**

```bash
git add -A
git commit -m "feat(s7): add monitor mode and $O motion injection to insect_tracker.py

--monitor flag displays $S status (battery, error, state) and $E error frames
from STM32 in real-time. send_motion() helper for injecting test $O frames.

Co-Authored-By: Claude <noreply@anthropic.com>"
```

---

## Integration Verification Checklist

After all tasks complete, run these end-to-end checks:

- [ ] **Power-on:** STM32 boots → LED 3-blink → servo centers → OV5640 CHIP_ID OK log
- [ ] **AI Mode:** `python insect_tracker.py --port COM3` → YOLO detects insect → $T frames → gimbal tracks
- [ ] **Onboard Mode:** Long-press key → switch to ONBOARD → blob tracker follows colored object
- [ ] **Chassis:** Connect STM32↔ESP32 UART → $O frames received → motors move omnidirectionally
- [ ] **Safety:** Short-press key → emergency stop → all motion halts
- [ ] **Config:** Send `$C,pid,profile,2#` → gimbal response faster
- [ ] **Fallback:** Disconnect UART2 → AI mode times out → auto-fallback to ONBOARD mode
- [ ] **Watchdog:** Kill FreeRTOS task → IWDG resets STM32 within 100ms
- [ ] **Monitor:** `python insect_tracker.py --port COM3 --monitor` → $S frames every 500ms

---

## Build Commands Reference

```bash
# ESP32-S3 build
cd /d/Claude/Carmer/04_uart1
idf.py build

# ESP32-S3 flash
idf.py -p COM4 flash

# STM32F407 build (Keil MDK)
# Open 1-3/Project.uvprojx in Keil → Build (F7)

# STM32F407 flash via OpenOCD + ST-Link V2
openocd -f interface/stlink-v2.cfg -f target/stm32f4x.cfg \
  -c "program build/Project.hex verify reset exit"

# Python tracker
cd /d/Claude/Carmer/tools
python insect_tracker.py --port COM3 --model yolov8n.pt

# Python monitor (separate terminal)
python insect_tracker.py --port COM3 --monitor
```

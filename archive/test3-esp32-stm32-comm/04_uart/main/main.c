/**
 * @file        main.c
 * @brief       ESP32-S3 8-Channel Line Tracking + IR Remote Control Car
 * @details     Dual-mode smart car firmware:
 *              - MODE_LINE_TRACK: Follows black line using 8-channel IR sensor
 *                via UART. PID steering control at ~100 Hz.
 *              - MODE_IR_REMOTE:  Manual control via NEC infrared remote
 *                (VS1838B/HX1838 receiver on GPIO38).
 *
 *              Controls:
 *              - Short press BOOT (< 2s):  start / stop the car
 *              - Long  press BOOT (>= 2s): switch mode (line-track <-> IR remote)
 *
 *              LED indicators:
 *              - OFF          = car stopped
 *              - ON solid     = line tracking running
 *              - Slow blink   = IR remote mode (stopped)
 *              - Fast blink   = IR remote running
 */

#include "bsp_config.h"
#include "bsp_uart.h"
#include "bsp_motor_iic.h"
#include "app_motor.h"
#include "app_usart.h"
#include "app_irtracking.h"
#include "app_ir_remote.h"
#include "app_vision.h"
#include "bsp_ir_remote.h"
#include "key.h"
#include "led.h"
#include "nvs_flash.h"
#include "esp_system.h"

/* -------- Task definitions -------- */
#define IR_UART_TASK_STACK      3072
#define CONTROL_TASK_STACK      4096
#define KEY_TASK_STACK          2560
#define IR_UART_TASK_PRIO       9
#define CONTROL_TASK_PRIO       10
#define KEY_TASK_PRIO            5
#define JETSON_UART_TASK_STACK   3072
#define JETSON_UART_TASK_PRIO    9

/* -------- Operation modes -------- */
typedef enum {
    MODE_LINE_TRACK = 0,    /* 8-channel IR sensor line following */
    MODE_IR_REMOTE  = 1,    /* NEC infrared remote control */
    MODE_VISION     = 2,    /* Jetson vision follow */
} car_mode_t;

/* -------- Global state (non-static: shared with app_vision.c) -------- */
volatile bool       g_car_running = false;
volatile car_mode_t g_mode        = MODE_LINE_TRACK;

/*
 * Task A -- IR sensor UART reader (priority 9).
 *
 * Reads bytes in batches from the IR sensor UART. When data streams in
 * continuously the uart_read_bytes() call never times out and the task
 * never blocks — so we explicitly yield after every ~1000 bytes to give
 * the IDLE task a chance to run (and reset the task WDT).
 *
 * Control task runs at higher priority (10) and pre-empts us on its
 * 100 Hz schedule, so line-walking latency is guaranteed.
 */
static void ir_uart_task(void *arg)
{
    uint32_t byte_count = 0;
    uint32_t no_data_ms = 0;
    bool     warned_no_data = false;
    bool     first_byte_logged = false;

    while (1) {
        uint8_t batch[64];
        int n = uart_read_bytes(IR_UART_PORT, batch, sizeof(batch),
                                pdMS_TO_TICKS(10));
        if (n > 0) {
            for (int i = 0; i < n; i++) {
                deal_ir_usart(batch[i]);
            }
            if (!first_byte_logged) {
                ESP_LOGI(TAG, "IR sensor online (first byte: 0x%02X)", batch[0]);
                first_byte_logged = true;
            }
            byte_count += n;
            no_data_ms = 0;
            warned_no_data = false;

            /* Periodic yield: ~87 ms of data @ 115200 baud, then
             * block 10 ms so IDLE can run. Threshold trades off
             * throughput (~91% of wire speed) against WDT safety. */
            if (byte_count >= 1000) {
                byte_count = 0;
                vTaskDelay(1);
            }
        } else {
            no_data_ms += 10;
            /* True one-shot: fire once per data-loss event. */
            if (no_data_ms >= 5000 && !warned_no_data) {
                ESP_LOGW(TAG, "NO UART DATA for 5 seconds! Check wiring & baud rate.");
                warned_no_data = true;
            }
            /* uart_read_bytes already blocked for 10 ms — IDLE got CPU */
        }
    }
}

/*
 * Task B -- main control loop (priority 10, ~100 Hz).
 *
 * Dispatches to the active mode:
 *   MODE_LINE_TRACK -> line_walking()       (PID line following)
 *   MODE_IR_REMOTE  -> app_ir_remote_task()  (manual IR control)
 */
static void control_task(void *arg)
{
    vTaskDelay(pdMS_TO_TICKS(500));

    while (1) {
        if (g_mode == MODE_LINE_TRACK) {
            if (g_car_running) {
                line_walking();
            }
            /* Keep RMT alive even in line-track mode */
            bsp_ir_remote_drain();
        } else if (g_mode == MODE_VISION) {
            /* Vision mode: motor control handled by jetson_uart_task.
             * Just drain RMT to keep the IR receiver buffer from filling. */
            bsp_ir_remote_drain();
        } else {
            app_ir_remote_task(g_car_running);
        }
        vTaskDelay(1);
    }
}

/*
 * Task C -- button handler with mode switching (priority 5).
 *
 * Short press (< 2s):  toggle car start / stop
 * Long  press (>= 2s):  switch between line-track and IR-remote modes
 */
static void key_task(void *arg)
{
    uint32_t press_start_ms = 0;
    bool     pressing       = false;
    bool     long_triggered = false;

    while (1) {
        uint8_t key = key_scan(0);  /* mode=0: debounced edge detect only */

        if (key == BOOT_PRES) {
            /* Button just pressed (debounced).  Track hold time via
             * direct GPIO reads — key_scan(0) only reports the edge. */
            if (!pressing) {
                pressing       = true;
                long_triggered = false;
                press_start_ms = esp_log_timestamp();
            }
        }

        /* While button is physically held (active-low: BOOT == 0),
         * monitor elapsed time for long-press detection. */
        if (pressing && (BOOT == 0)) {
            uint32_t elapsed = esp_log_timestamp() - press_start_ms;

            if (elapsed >= 2000 && !long_triggered) {
                /* ---- LONG PRESS: switch mode ---- */
                long_triggered = true;
                g_car_running  = false;
                control_speed(0, 0, 0, 0);
                LED(1);  /* LED off during mode switch */

                if (g_mode == MODE_LINE_TRACK) {
                    g_mode = MODE_IR_REMOTE;
                    ESP_LOGI(TAG, ">>> Mode switched to: IR REMOTE <<<");
                } else if (g_mode == MODE_IR_REMOTE) {
                    g_mode = MODE_VISION;
                    ESP_LOGI(TAG, ">>> Mode switched to: VISION FOLLOW <<<");
                } else {
                    g_mode = MODE_LINE_TRACK;
                    ESP_LOGI(TAG, ">>> Mode switched to: LINE TRACKING <<<");
                }
            }
        }

        /* Button released (BOOT == 1) */
        if (pressing && (BOOT == 1)) {
            if (!long_triggered) {
                /* ---- SHORT PRESS: toggle run/stop ---- */
                g_car_running = !g_car_running;

                if (g_car_running) {
                    ESP_LOGI(TAG, ">>> Car STARTED [%s] <<<",
                             g_mode == MODE_LINE_TRACK ? "LINE_TRACK" :
                             g_mode == MODE_VISION    ? "VISION" : "IR_REMOTE");
                    LED(0);  /* LED on = running */

                    if (g_mode == MODE_LINE_TRACK) {
                        send_ir_control_cmd(0, 0, 1);
                        vTaskDelay(pdMS_TO_TICKS(200));
                    }
                } else {
                    ESP_LOGI(TAG, ">>> Car STOPPED <<<");
                    LED(1);  /* LED off */
                    control_speed(0, 0, 0, 0);
                }
            }
            pressing = false;
        }

        /* ---- LED patterns when car is stopped ---- */
        if (!g_car_running && !pressing) {
            if (g_mode == MODE_IR_REMOTE) {
                /* Slow blink: toggle LED every ~500ms to indicate IR mode */
                static uint32_t last_blink = 0;
                uint32_t now = esp_log_timestamp();
                if (now - last_blink >= 500) {
                    LED_TOGGLE();
                    last_blink = now;
                }
            } else {
                LED(1);  /* LED off = line-track mode, stopped */
            }
        }

        vTaskDelay(pdMS_TO_TICKS(50));
    }
}

/* ================================================================
 *  Application entry point
 * ================================================================ */
void app_main(void)
{
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        nvs_flash_erase();
        nvs_flash_init();
    }

    ESP_LOGI(TAG, "========================================");
    ESP_LOGI(TAG, " Line Tracking + IR Remote Control Car");
    ESP_LOGI(TAG, " Platform: ESP32-S3 (DNESP32S3)");
    ESP_LOGI(TAG, "========================================");

    /* ---- Hardware init ---- */
    led_init();
    LED(1);                             /* LED off initially */

    key_init();

    motor_iic_init();                   /* I2C for motor driver module */
    bsp_uart_ir_init();                 /* UART for 8-ch IR line sensor */
    app_ir_remote_init();               /* RMT for IR remote receiver */
    bsp_jetson_uart_init();             /* UART2 for Jetson vision follow */

    /* ---- Configure motor parameters ---- */
    set_motor_config(MOTOR_TYPE);

    /* ---- Set IR sensor to digital-only mode ---- */
    send_ir_control_cmd(0, 0, 1);
    vTaskDelay(pdMS_TO_TICKS(100));

    /* ---- Start tasks ---- */
    xTaskCreate(ir_uart_task, "ir_uart", IR_UART_TASK_STACK, NULL,
                IR_UART_TASK_PRIO, NULL);
    xTaskCreate(control_task, "control", CONTROL_TASK_STACK, NULL,
                CONTROL_TASK_PRIO, NULL);
    xTaskCreate(key_task, "key_task", KEY_TASK_STACK, NULL,
                KEY_TASK_PRIO, NULL);
    xTaskCreate(jetson_uart_task, "jetson_uart", JETSON_UART_TASK_STACK, NULL,
                JETSON_UART_TASK_PRIO, NULL);

    ESP_LOGI(TAG, "Ready.");
    ESP_LOGI(TAG, "  BOOT short press -> Start/Stop");
    ESP_LOGI(TAG, "  BOOT long press  -> Switch mode (Line Track -> IR Remote -> Vision)");
    ESP_LOGI(TAG, "  Default mode: LINE TRACKING");
}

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
static portMUX_TYPE g_chassis_lock = portMUX_INITIALIZER_UNLOCKED;

/*
 * Task A -- UART command receiver.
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
                    /* Stop immediately via proven motor control */
                    if (cmd.v_x == 0 && cmd.v_y == 0 && cmd.v_z == 0) {
                        motion_car_control(0, 0, 0);
                    }
                    bool start_chassis = false;
                    portENTER_CRITICAL(&g_chassis_lock);
                    if (!g_chassis_running) {
                        g_chassis_running = true;
                        start_chassis = true;
                    }
                    portEXIT_CRITICAL(&g_chassis_lock);
                    if (start_chassis) {
                        ESP_LOGI(TAG, "First motion cmd -- chassis ACTIVE");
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
        portENTER_CRITICAL(&g_chassis_lock);
        bool running_snapshot = g_chassis_running;
        portEXIT_CRITICAL(&g_chassis_lock);
        if (running_snapshot &&
            (now_ms - last_cmd_ms) > MOTION_CMD_TIMEOUT_MS) {
            ESP_LOGW(TAG, "Motion cmd timeout %dms -- emergency stop",
                     MOTION_CMD_TIMEOUT_MS);
            MotionCmd_t stop = { .v_x = 0, .v_y = 0, .v_z = 0, .valid = 1 };
            chassis_set_command(stop);
            portENTER_CRITICAL(&g_chassis_lock);
            g_chassis_running = false;
            portEXIT_CRITICAL(&g_chassis_lock);
        }
    }
}

/*
 * Task B -- chassis motor control loop (100Hz).
 * Runs mecanum kinematics + I2C motor output.
 * Sends $S status frame back to STM32 every 500ms.
 */
static void chassis_ctl_task(void *arg)
{
    TickType_t last_wake = xTaskGetTickCount();
    uint32_t last_status_ms = 0;

    while (1) {
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(10));
        uint32_t now_ms = esp_timer_get_time() / 1000;

        portENTER_CRITICAL(&g_chassis_lock);
        bool run = g_chassis_running;
        portEXIT_CRITICAL(&g_chassis_lock);

        if (run) {
            chassis_tick();
        }

        /* Periodic $S status feedback to STM32 (every 500ms) */
        if ((now_ms - last_status_ms) >= 500) {
            last_status_ms = now_ms;
            char status_buf[32];
            uint8_t state = run ? 1 : 0;
            int len = snprintf(status_buf, sizeof(status_buf),
                               "$S,0,%u,%u#\r\n", 0, state);
            uart_write_bytes(TRACK_UART_PORT, status_buf, len);
        }
    }
}

/*
 * Task C -- button handler.
 * BOOT toggles chassis run/stop.
 */
static void key_task(void *arg)
{
    while (1) {
        uint8_t key = key_scan(0);
        if (key == BOOT_PRES) {
            portENTER_CRITICAL(&g_chassis_lock);
            g_chassis_running = !g_chassis_running;
            bool new_state = g_chassis_running;
            portEXIT_CRITICAL(&g_chassis_lock);
            if (new_state) {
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

    /* Motor config — then wait for driver to settle */
    set_motor_config(MOTOR_TYPE);
    vTaskDelay(pdMS_TO_TICKS(500));

    /* Start tasks */
    xTaskCreate(track_uart_task, "track_uart", TRACK_UART_STACK, NULL,
                TRACK_UART_PRIO, NULL);
    xTaskCreate(chassis_ctl_task, "chassis_ctl", CHASSIS_CTL_STACK, NULL,
                CHASSIS_CTL_PRIO, NULL);
    xTaskCreate(key_task, "key_task", KEY_TASK_STACK, NULL,
                KEY_TASK_PRIO, NULL);

    ESP_LOGI(TAG, "Ready. BOOT button to start/stop. Waiting for $O frames...");
}


#include "bsp_config.h"
#include "bsp_uart.h"
#include "bsp_motor_iic.h"
#include "app_motor.h"
#include "app_usart.h"
#include "app_irtracking.h"
#include "key.h"
#include "led.h"
#include "nvs_flash.h"
#include "esp_system.h"

#define IR_UART_TASK_STACK    3072
#define CONTROL_TASK_STACK    4096
#define KEY_TASK_STACK        2560
#define IR_UART_TASK_PRIO     9
#define CONTROL_TASK_PRIO     10
#define KEY_TASK_PRIO         5

static volatile bool g_car_running = false;

/*
 * Task A -- IR sensor UART reader (priority 9).
 *
 * Reads bytes in batches from the sensor UART.  When data streams in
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
             * block 10 ms so IDLE can run.  Threshold trades off
             * throughput (~91 % of wire speed) against WDT safety. */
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
 * Task B -- line tracking control loop.
 * Runs the priority-judgement + PID + motion-control pipeline at ~100 Hz.
 */
static void control_task(void *arg)
{
    vTaskDelay(pdMS_TO_TICKS(500));

    while (1) {
        if (g_car_running) {
            line_walking();
        }
        /* 1 tick = 10 ms @ 100 Hz FreeRTOS tick rate.
         * Must be >= 1 tick — pdMS_TO_TICKS(2) rounds to 0 and does NOT block! */
        vTaskDelay(1);
    }
}

/*
 * Task C -- button handler.
 * BOOT button toggles car start/stop. LED indicates running state.
 */
static void key_task(void *arg)
{
    while (1) {
        uint8_t key = key_scan(0);
        if (key == BOOT_PRES) {
            g_car_running = !g_car_running;

            if (g_car_running) {
                ESP_LOGI(TAG, ">>> Car STARTED <<<");
                LED(0);                             /* LED on = running */
                send_ir_control_cmd(0, 0, 1);       /* re-enable digital mode */
                vTaskDelay(pdMS_TO_TICKS(200));     /* let IR sensor recover */
            } else {
                ESP_LOGI(TAG, ">>> Car STOPPED <<<");
                LED(1);                             /* LED off = stopped */
                control_speed(0, 0, 0, 0);          /* stop all motors */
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
    ESP_LOGI(TAG, " 8-Channel Line Tracking Car");
    ESP_LOGI(TAG, " Platform: ESP32-S3 (DNESP32S3)");
    ESP_LOGI(TAG, "========================================");

    /* ---- Hardware init ---- */
    led_init();
    LED(1);                             /* LED off initially */

    key_init();

    motor_iic_init();                   /* I2C for motor driver module */
    bsp_uart_ir_init();                 /* UART for IR sensor module */

    /* ---- Configure motor parameters ---- */
    set_motor_config(MOTOR_TYPE);

    /* ---- Set IR module to digital-only mode ---- */
    send_ir_control_cmd(0, 0, 1);
    vTaskDelay(pdMS_TO_TICKS(100));

    /* ---- Start tasks ---- */
    xTaskCreate(ir_uart_task, "ir_uart", IR_UART_TASK_STACK, NULL,
                IR_UART_TASK_PRIO, NULL);
    xTaskCreate(control_task, "control", CONTROL_TASK_STACK, NULL,
                CONTROL_TASK_PRIO, NULL);
    xTaskCreate(key_task, "key_task", KEY_TASK_STACK, NULL,
                KEY_TASK_PRIO, NULL);

    ESP_LOGI(TAG, "Ready. Press BOOT button to start/stop the car.");
}

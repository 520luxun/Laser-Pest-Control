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
#define I2C_SCL_GPIO        GPIO_NUM_4 // SCL pin for I2C master (ESP32)
#define I2C_SDA_GPIO        GPIO_NUM_5 // SDA pin for I2C master (ESP32)
#define I2C_MASTER_PORT     I2C_NUM_0
#define I2C_MASTER_FREQ     100000      /* 100 kHz */

/* UART for IR sensor module */
#define IR_UART_PORT        UART_NUM_1
#define IR_UART_TX          GPIO_NUM_35 // TX pin for UART1 (ESP32-S3)
#define IR_UART_RX          GPIO_NUM_36 // RX pin for UART1 (ESP32-S3), connected to IR sensor module's TX pin
#define IR_UART_BAUDRATE    115200

/* RMT for IR remote receiver module (VS1838B/HX1838, 38kHz carrier)
 * On Alientek DNESP32S3 board, the IR receiver is on GPIO2 (matches
 * the official 16_infrared_reception reference example). */
#define IR_REMOTE_GPIO      GPIO_NUM_2  // Data pin for IR receiver module

/* UART for Jetson vision follow (UART2: GPIO17=TX, GPIO18=RX) */
#define JETSON_UART_PORT    UART_NUM_2
#define JETSON_UART_TX      GPIO_NUM_17
#define JETSON_UART_RX      GPIO_NUM_18
#define JETSON_UART_BAUD    115200
#define VISION_AUTOSTOP_MS  500     /* auto-stop car if no frame received within this period */

/* -------- Type aliases (STM32 → stdint) -------- */
typedef uint8_t  u8;
typedef uint16_t u16;
typedef uint32_t u32;

/* -------- Motor inversion (0=normal, 1=reverse) -------- */
#define INV_M1              0
#define INV_M2              0
#define INV_M3              0
#define INV_M4              0

/* -------- Motor chassis type -------- */
#define MOTOR_TYPE 2  /* 1:520 2:310 3:encoder_TT 4:TT_reduction 5:L-type_520 */

/* -------- Debug tag -------- */
#define TAG "LINE_TRACK"

#endif /* BSP_CONFIG_H */

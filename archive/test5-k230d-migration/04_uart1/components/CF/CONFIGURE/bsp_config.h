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
#define I2C_MASTER_FREQ     100000      /* 100 kHz */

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
#define TRACK_UART_RX       GPIO_NUM_18
#define TRACK_UART_BAUDRATE 115200

/* -------- Chassis safety -------- */
#define MOTION_CMD_TIMEOUT_MS  1000   /* 1s no cmd → stop */
#define BAT_ADC_CHANNEL        ADC_CHANNEL_0
#define BAT_ADC_UNIT           ADC_UNIT_1

#endif

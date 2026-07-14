#ifndef CONFIG_H
#define CONFIG_H

#include "stm32f4xx.h"
#include <stdint.h>
#include <string.h>
#include <stdio.h>

/* ====== 系统时钟 ====== */
#define SYSTICK_PERIOD_MS   5           /* 主循环周期 5ms → 200Hz */
#define MAIN_LOOP_HZ        200

/* ====== 引脚定义 ====== */
/* USART1 — 连接ESP32-S3小车 */
#define UART1_PORT          USART1
#define UART1_TX_PIN        GPIO_Pin_9      /* PA9 */
#define UART1_RX_PIN        GPIO_Pin_10     /* PA10 */
#define UART1_GPIO          GPIOA
#define UART1_BAUDRATE      115200

/* USART2 — 连接PC/K230D (YOLO数据) */
#define UART2_PORT          USART2
#define UART2_TX_PIN        GPIO_Pin_2      /* PA2 */
#define UART2_RX_PIN        GPIO_Pin_3      /* PA3 */
#define UART2_GPIO          GPIOA
#define UART2_BAUDRATE      115200

/* TIM2 PWM — X轴舵机 (CH1=PA0, 避免与OV5640 XCLK冲突) */
#define SERVO_TIM_X         TIM2
#define SERVO_GPIO_X        GPIOA
#define SERVO_X_CH          TIM_Channel_1
#define SERVO_X_PIN         GPIO_Pin_0

/* TIM1 PWM — Y轴舵机 (CH2=PE11) */
#define SERVO_TIM_Y         TIM1
#define SERVO_GPIO_Y        GPIOE
#define SERVO_Y_CH          TIM_Channel_2
#define SERVO_Y_PIN         GPIO_Pin_11

/* LED + KEY */
#define LED_PORT            GPIOC
#define LED_PIN             GPIO_Pin_13     /* PC13 onboard user LED */
#define KEY_PORT            GPIOA
#define KEY_PIN             GPIO_Pin_15

/* ====== 舵机PWM参数 ====== */
#define SERVO_FREQ_HZ       50              /* 50Hz → 20ms周期 */
#define SERVO_MIN_US        500             /* 0° */
#define SERVO_MAX_US        2500            /* 180° */
#define SERVO_CENTER_US     1500            /* 90° 中位值 */
#define SERVO_TIM_PRESCALER 83              /* 84MHz/(83+1)=1MHz → 1us/tick */
#define SERVO_TIM_PERIOD    19999           /* 20000-1 */

/* ====== 卡尔曼滤波器参数 ====== */
#define KF_DT               0.005f          /* 5ms dt */
#define KF_Q_POS            0.05f           /* 位置过程噪声 (was 0.01, faster response) */
#define KF_Q_VEL            0.1f            /* 速度过程噪声 */
#define KF_R_X              3.0f            /* X观测噪声 (was 5.0, trust measurement more) */
#define KF_R_Y              3.0f            /* Y观测噪声 (was 5.0) */
#define KF_INIT_FRAMES      1               /* 1 frame to init (was 3 for test) */

/* ====== PID参数 ====== */
/* X轴 (水平旋转) */
#define PID_X_KP            0.5f            /* was 0.8, reduce overshoot */
#define PID_X_KI            0.02f
#define PID_X_KD            0.5f            /* was 0.3, stronger damping */
#define PID_X_IMAX          150.0f          /* was 200, limit windup */
#define PID_X_IMIN          -150.0f

/* Y轴 (俯仰) */
#define PID_Y_KP            0.4f            /* was 0.6, Y-axis more inertia */
#define PID_Y_KI            0.01f
#define PID_Y_KD            0.2f
#define PID_Y_IMAX          100.0f          /* was 150 */
#define PID_Y_IMIN          -100.0f

/* 死区 */
#define PID_DEADBAND_PX     5               /* was 10, smaller deadband */

/* ====== 追踪参数 ====== */
#define IMG_CENTER_X        320
#define IMG_CENTER_Y        240
#define IMG_WIDTH           640
#define IMG_HEIGHT          480

#define REF_AREA            4800.0f         /* 1m处参考面积 (80×60) */
#define AREA_RATIO_FAR      0.12f           /* was 0.15, trigger approach earlier */
#define AREA_RATIO_NEAR     25.0f           /* >25.0 → 太近(需后退) */
#define AREA_HYST_DOWN      0.10f           /* was 0.05, double hysteresis band */

#define FORWARD_SPEED       400             /* 前进速度 */
#define RETREAT_SPEED       250             /* 后退速度(慢一些) */

#define TARGET_TIMEOUT_MS   1500            /* was 1000, more tolerant of brief loss */

/* ====== UART缓冲区 ====== */
#define UART_RX_BUF_SIZE    256
#define UART_TX_BUF_SIZE    128

/* ====== 调试宏 ====== */
#ifdef DEBUG
  #define DBG(...)  printf(__VA_ARGS__)
#else
  #define DBG(...)
#endif

#define LED_ON()   GPIO_ResetBits(LED_PORT, LED_PIN)
#define LED_OFF()  GPIO_SetBits(LED_PORT, LED_PIN)
#define LED_TOG()  GPIO_ToggleBits(LED_PORT, LED_PIN)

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
#define GIMBAL_DEADBAND_PX  60
#define GIMBAL_EDGE_PX      100
#define COOP_ROT_SPEED      200
#define COOP_LAT_SPEED      200

typedef enum {
    TRACK_MODE_AI      = 0,
    TRACK_MODE_ONBOARD = 1
} TrackModeConfig_t;

#endif /* CONFIG_H */

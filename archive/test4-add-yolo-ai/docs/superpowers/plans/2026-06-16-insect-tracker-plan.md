# 昆虫追踪系统 实现计划

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 构建 OV564+YOLO→STM32F407云台追踪→ESP32小车联动的昆虫追踪系统

**Architecture:** STM32F407作为中心主控(裸机,5ms主循环)，PC端YOLOv8检测通过UART2发送目标坐标，STM32运行卡尔曼滤波+双轴PID控制云台舵机，同时根据目标面积决策小车前进/后退，通过UART1发送指令控制ESP32-S3麦克纳姆轮底盘。

**Tech Stack:** STM32F407(C, CMSIS, eIDE) + ESP32-S3(C, FreeRTOS, ESP-IDF) + Python(YOLOv8, pyserial, OpenCV)

---

## 文件结构总览

```
创建 20 个文件:
  Project/User/config.h           — 引脚/参数/协议宏 (~80行)
  Project/User/main.c             — 系统初始化+5ms主循环 (~150行)
  Project/User/stm32f4xx_it.c     — USART2 RX中断+SysTick (~60行)
  Project/User/kalman.c/h         — 2D卡尔曼滤波器 (~105行)
  Project/User/pid.c/h            — PID控制器 (~80行)
  Project/User/servo.c/h          — TIM1 PWM舵机 (~65行)
  Project/User/protocol.c/h       — UART帧解析/打包 (~130行)
  Project/User/tracker.c/h        — 追踪主逻辑 (~130行)
  Project/User/uart_bridge.c/h    — 双路UART管理 (~100行)
  tools/insect_tracker.py         — YOLO检测+串口发送 (~200行)
  tools/requirements.txt          — Python依赖
  tools/calibrate_gimbal.py       — 云台校准 (~60行)
  tools/monitor.py                — 串口监控 (~40行)
  04_uart1/components/APP/APP_TRACKING/app_tracking.c/h — ESP32追踪组件

修改 5 个文件:
  04_uart1/main/main.c                                — +40行
  04_uart1/components/CF/CONFIGURE/bsp_config.h       — +15行
  04_uart1/components/APP/IRTRACKING/app_irtracking.c — +2行
  04_uart1/components/APP/CMakeLists.txt              — +1行
```

---

## Stage 1: STM32F407 基础框架 (UART + 舵机)

### Task 1.1: config.h — 项目配置头文件

**Files:**
- Create: `Project/User/config.h`

- [ ] **Step 1: 写入 config.h**

```c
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

/* TIM1 PWM — 双轴云台舵机 */
#define SERVO_TIM           TIM1
#define SERVO_GPIO_X        GPIOA           /* CH1=PA8 */
#define SERVO_GPIO_Y        GPIOE           /* CH2=PE11 */
#define SERVO_X_CH          TIM_Channel_1
#define SERVO_Y_CH          TIM_Channel_2
#define SERVO_X_PIN         GPIO_Pin_8
#define SERVO_Y_PIN         GPIO_Pin_11

/* LED + KEY */
#define LED_PORT            GPIOE
#define LED_PIN             GPIO_Pin_0
#define KEY_PORT            GPIOE
#define KEY_PIN             GPIO_Pin_2

/* ====== 舵机PWM参数 ====== */
#define SERVO_FREQ_HZ       50              /* 50Hz → 20ms周期 */
#define SERVO_MIN_US        500             /* 0° */
#define SERVO_MAX_US        2500            /* 180° */
#define SERVO_CENTER_US     1500            /* 90° 中位值 */
#define SERVO_TIM_PRESCALER 83              /* 84MHz/(83+1)=1MHz → 1us/tick */
#define SERVO_TIM_PERIOD    19999           /* 20000-1 */

/* ====== 卡尔曼滤波器参数 ====== */
#define KF_DT               0.005f          /* 5ms dt */
#define KF_Q_POS            0.01f           /* 位置过程噪声 */
#define KF_Q_VEL            0.1f            /* 速度过程噪声 */
#define KF_R_X              5.0f            /* X观测噪声(像素²) */
#define KF_R_Y              5.0f            /* Y观测噪声(像素²) */
#define KF_INIT_FRAMES      3               /* 连续N帧确认后初始化 */

/* ====== PID参数 ====== */
/* X轴 (水平旋转) */
#define PID_X_KP            0.8f
#define PID_X_KI            0.02f
#define PID_X_KD            0.3f
#define PID_X_IMAX          200.0f
#define PID_X_IMIN          -200.0f

/* Y轴 (俯仰) */
#define PID_Y_KP            0.6f
#define PID_Y_KI            0.01f
#define PID_Y_KD            0.2f
#define PID_Y_IMAX          150.0f
#define PID_Y_IMIN          -150.0f

/* 死区 */
#define PID_DEADBAND_PX     10              /* ±10px内不输出 */

/* ====== 追踪参数 ====== */
#define IMG_CENTER_X        320
#define IMG_CENTER_Y        240
#define IMG_WIDTH           640
#define IMG_HEIGHT          480

#define REF_AREA            4800.0f         /* 1m处参考面积 (80×60) */
#define AREA_RATIO_FAR      0.30f           /* <0.30 → 太远 */
#define AREA_RATIO_NEAR     2.00f           /* >2.00 → 太近 */
#define AREA_HYST_DOWN      0.05f           /* 滞后带 */

#define FORWARD_SPEED       400             /* 前进速度 */
#define RETREAT_SPEED       250             /* 后退速度(慢一些) */

#define TARGET_TIMEOUT_MS   1000            /* >1s无数据 → 归中 */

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

#endif /* CONFIG_H */
```

- [ ] **Step 2: 验证 — 在eIDE中编译通过，无语法错误**

---

### Task 1.2: uart_bridge.c/h — 双路UART管理

**Files:**
- Create: `Project/User/uart_bridge.h`
- Create: `Project/User/uart_bridge.c`

- [ ] **Step 1: 写入 uart_bridge.h**

```c
#ifndef UART_BRIDGE_H
#define UART_BRIDGE_H

#include "config.h"

void uart1_init(uint32_t baud);
void uart2_init(uint32_t baud);
void uart1_send_byte(uint8_t data);
void uart1_send_bytes(const uint8_t *data, uint16_t len);
void uart1_send_string(const char *str);
void uart2_send_byte(uint8_t data);
void uart2_send_string(const char *str);

/* USART2 RX ring buffer — filled by ISR, consumed by main loop */
extern volatile uint8_t  uart2_rx_buf[UART_RX_BUF_SIZE];
extern volatile uint16_t uart2_rx_head;
extern volatile uint16_t uart2_rx_tail;
extern volatile uint8_t  uart2_rx_complete;  /* set when '#' received */

uint8_t uart2_rx_available(void);
uint8_t uart2_read_byte(void);
void    uart2_reset_rx(void);

#endif
```

- [ ] **Step 2: 写入 uart_bridge.c**

```c
#include "uart_bridge.h"

volatile uint8_t  uart2_rx_buf[UART_RX_BUF_SIZE];
volatile uint16_t uart2_rx_head = 0;
volatile uint16_t uart2_rx_tail = 0;
volatile uint8_t  uart2_rx_complete = 0;

/* ---- USART1 (→ ESP32) ---- */
void uart1_init(uint32_t baud)
{
    GPIO_InitTypeDef  gpio;
    USART_InitTypeDef usart;

    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOA, ENABLE);
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_USART1, ENABLE);

    GPIO_PinAFConfig(GPIOA, GPIO_PinSource9, GPIO_AF_USART1);
    GPIO_PinAFConfig(GPIOA, GPIO_PinSource10, GPIO_AF_USART1);

    gpio.GPIO_Pin   = UART1_TX_PIN | UART1_RX_PIN;
    gpio.GPIO_Mode  = GPIO_Mode_AF;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    gpio.GPIO_OType = GPIO_OType_PP;
    gpio.GPIO_PuPd  = GPIO_PuPd_UP;
    GPIO_Init(GPIOA, &gpio);

    usart.USART_BaudRate            = baud;
    usart.USART_WordLength          = USART_WordLength_8b;
    usart.USART_StopBits            = USART_StopBits_1;
    usart.USART_Parity              = USART_Parity_No;
    usart.USART_HardwareFlowControl  = USART_HardwareFlowControl_None;
    usart.USART_Mode                = USART_Mode_Tx | USART_Mode_Rx;
    USART_Init(USART1, &usart);
    USART_Cmd(USART1, ENABLE);
}

void uart1_send_byte(uint8_t data)
{
    while (USART_GetFlagStatus(USART1, USART_FLAG_TXE) == RESET);
    USART_SendData(USART1, data);
}

void uart1_send_bytes(const uint8_t *data, uint16_t len)
{
    for (uint16_t i = 0; i < len; i++) {
        uart1_send_byte(data[i]);
    }
}

void uart1_send_string(const char *str)
{
    while (*str) uart1_send_byte((uint8_t)*str++);
}

/* ---- USART2 (← PC/K230D YOLO data) ---- */
void uart2_init(uint32_t baud)
{
    GPIO_InitTypeDef  gpio;
    USART_InitTypeDef usart;
    NVIC_InitTypeDef  nvic;

    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOA, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_USART2, ENABLE);

    GPIO_PinAFConfig(GPIOA, GPIO_PinSource2, GPIO_AF_USART2);
    GPIO_PinAFConfig(GPIOA, GPIO_PinSource3, GPIO_AF_USART2);

    gpio.GPIO_Pin   = UART2_TX_PIN | UART2_RX_PIN;
    gpio.GPIO_Mode  = GPIO_Mode_AF;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    gpio.GPIO_OType = GPIO_OType_PP;
    gpio.GPIO_PuPd  = GPIO_PuPd_UP;
    GPIO_Init(GPIOA, &gpio);

    usart.USART_BaudRate            = baud;
    usart.USART_WordLength          = USART_WordLength_8b;
    usart.USART_StopBits            = USART_StopBits_1;
    usart.USART_Parity              = USART_Parity_No;
    usart.USART_HardwareFlowControl  = USART_HardwareFlowControl_None;
    usart.USART_Mode                = USART_Mode_Tx | USART_Mode_Rx;
    USART_Init(USART2, &usart);

    /* RX interrupt */
    USART_ITConfig(USART2, USART_IT_RXNE, ENABLE);
    nvic.NVIC_IRQChannel                   = USART2_IRQn;
    nvic.NVIC_IRQChannelPreemptionPriority  = 1;
    nvic.NVIC_IRQChannelSubPriority         = 0;
    nvic.NVIC_IRQChannelCmd                = ENABLE;
    NVIC_Init(&nvic);

    USART_Cmd(USART2, ENABLE);
}

void uart2_send_byte(uint8_t data)
{
    while (USART_GetFlagStatus(USART2, USART_FLAG_TXE) == RESET);
    USART_SendData(USART2, data);
}

void uart2_send_string(const char *str)
{
    while (*str) uart2_send_byte((uint8_t)*str++);
}

/* ---- Ring buffer for main loop ---- */
uint8_t uart2_rx_available(void)
{
    return (uart2_rx_head != uart2_rx_tail);
}

uint8_t uart2_read_byte(void)
{
    uint8_t data = uart2_rx_buf[uart2_rx_tail];
    uart2_rx_tail = (uart2_rx_tail + 1) % UART_RX_BUF_SIZE;
    return data;
}

void uart2_reset_rx(void)
{
    uart2_rx_head = 0;
    uart2_rx_tail = 0;
    uart2_rx_complete = 0;
}
```

---

### Task 1.3: stm32f4xx_it.c — 中断服务

**Files:**
- Create: `Project/User/stm32f4xx_it.c`

- [ ] **Step 1: 写入 stm32f4xx_it.c**

```c
#include "config.h"
#include "uart_bridge.h"

extern volatile uint32_t g_systick_flag;

void SysTick_Handler(void)
{
    g_systick_flag = 1;
}

void USART2_IRQHandler(void)
{
    if (USART_GetITStatus(USART2, USART_IT_RXNE) != RESET) {
        uint8_t ch = USART_ReceiveData(USART2);
        uint16_t next = (uart2_rx_head + 1) % UART_RX_BUF_SIZE;

        if (next != uart2_rx_tail) {
            uart2_rx_buf[uart2_rx_head] = ch;
            uart2_rx_head = next;
            if (ch == '#') {
                uart2_rx_complete = 1;
            }
        }
        USART_ClearITPendingBit(USART2, USART_IT_RXNE);
    }
}
```

---

### Task 1.4: servo.c/h — PWM舵机驱动

**Files:**
- Create: `Project/User/servo.h`
- Create: `Project/User/servo.c`

- [ ] **Step 1: 写入 servo.h**

```c
#ifndef SERVO_H
#define SERVO_H

#include "config.h"

void servo_init(void);
void servo_set_x(int16_t pulse_us);   /* 500-2500us */
void servo_set_y(int16_t pulse_us);
void servo_center(void);

#endif
```

- [ ] **Step 2: 写入 servo.c**

```c
#include "servo.h"

void servo_init(void)
{
    GPIO_InitTypeDef        gpio;
    TIM_TimeBaseInitTypeDef tim;
    TIM_OCInitTypeDef       oc;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_TIM1, ENABLE);

    /* PA8 (CH1) — X轴 */
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOA, ENABLE);
    GPIO_PinAFConfig(GPIOA, GPIO_PinSource8, GPIO_AF_TIM1);
    gpio.GPIO_Pin   = SERVO_X_PIN;
    gpio.GPIO_Mode  = GPIO_Mode_AF;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    gpio.GPIO_OType = GPIO_OType_PP;
    gpio.GPIO_PuPd  = GPIO_PuPd_UP;
    GPIO_Init(SERVO_GPIO_X, &gpio);

    /* PE11 (CH2) — Y轴 */
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOE, ENABLE);
    GPIO_PinAFConfig(GPIOE, GPIO_PinSource11, GPIO_AF_TIM1);
    gpio.GPIO_Pin = SERVO_Y_PIN;
    GPIO_Init(SERVO_GPIO_Y, &gpio);

    /* TIM1 base: 1MHz (1us tick) */
    TIM_TimeBaseStructInit(&tim);
    tim.TIM_Prescaler     = SERVO_TIM_PRESCALER;
    tim.TIM_Period        = SERVO_TIM_PERIOD;
    tim.TIM_CounterMode   = TIM_CounterMode_Up;
    tim.TIM_ClockDivision = TIM_CKD_DIV1;
    TIM_TimeBaseInit(SERVO_TIM, &tim);

    /* CH1 — X轴 PWM mode 1 */
    TIM_OCStructInit(&oc);
    oc.TIM_OCMode      = TIM_OCMode_PWM1;
    oc.TIM_OutputState = TIM_OutputState_Enable;
    oc.TIM_Pulse       = SERVO_CENTER_US;
    oc.TIM_OCPolarity  = TIM_OCPolarity_High;
    TIM_OC1Init(SERVO_TIM, &oc);
    TIM_OC1PreloadConfig(SERVO_TIM, TIM_OCPreload_Enable);

    /* CH2 — Y轴 */
    oc.TIM_Pulse = SERVO_CENTER_US;
    TIM_OC2Init(SERVO_TIM, &oc);
    TIM_OC2PreloadConfig(SERVO_TIM, TIM_OCPreload_Enable);

    TIM_ARRPreloadConfig(SERVO_TIM, ENABLE);
    TIM_CtrlPWMOutputs(SERVO_TIM, ENABLE);
    TIM_Cmd(SERVO_TIM, ENABLE);
}

void servo_set_x(int16_t pulse_us)
{
    if (pulse_us < SERVO_MIN_US) pulse_us = SERVO_MIN_US;
    if (pulse_us > SERVO_MAX_US) pulse_us = SERVO_MAX_US;
    TIM_SetCompare1(SERVO_TIM, (uint32_t)pulse_us);
}

void servo_set_y(int16_t pulse_us)
{
    if (pulse_us < SERVO_MIN_US) pulse_us = SERVO_MIN_US;
    if (pulse_us > SERVO_MAX_US) pulse_us = SERVO_MAX_US;
    TIM_SetCompare2(SERVO_TIM, (uint32_t)pulse_us);
}

void servo_center(void)
{
    servo_set_x(SERVO_CENTER_US);
    servo_set_y(SERVO_CENTER_US);
}
```

---

## Stage 2: 算法模块 (PID + 卡尔曼)

### Task 2.1: pid.c/h — PID控制器

**Files:**
- Create: `Project/User/pid.h`
- Create: `Project/User/pid.c`

- [ ] **Step 1: 写入 pid.h**

```c
#ifndef PID_H
#define PID_H

#include "config.h"

typedef struct {
    float kp, ki, kd;
    float integral;
    float error_prev;
    float imax, imin;
    float deadband;
    float output;
} PID_t;

void pid_init(PID_t *pid, float kp, float ki, float kd,
              float imax, float imin, float deadband);
float pid_calc(PID_t *pid, float error);
void pid_reset(PID_t *pid);

#endif
```

- [ ] **Step 2: 写入 pid.c**

```c
#include "pid.h"

void pid_init(PID_t *pid, float kp, float ki, float kd,
              float imax, float imin, float deadband)
{
    pid->kp         = kp;
    pid->ki         = ki;
    pid->kd         = kd;
    pid->imax       = imax;
    pid->imin       = imin;
    pid->deadband   = deadband;
    pid->integral   = 0.0f;
    pid->error_prev = 0.0f;
    pid->output     = 0.0f;
}

float pid_calc(PID_t *pid, float error)
{
    /* Deadband */
    if (error > -pid->deadband && error < pid->deadband) {
        error = 0.0f;
    }

    /* Proportional */
    float p_term = pid->kp * error;

    /* Integral with anti-windup */
    pid->integral += error;
    if (pid->integral > pid->imax) pid->integral = pid->imax;
    if (pid->integral < pid->imin) pid->integral = pid->imin;
    float i_term = pid->ki * pid->integral;

    /* Derivative */
    float d_term = pid->kd * (error - pid->error_prev);
    pid->error_prev = error;

    /* Zero-crossing: halve integral to reduce overshoot */
    if ((error > 0 && pid->error_prev < 0) || (error < 0 && pid->error_prev > 0)) {
        pid->integral *= 0.5f;
    }

    pid->output = p_term + i_term + d_term;
    return pid->output;
}

void pid_reset(PID_t *pid)
{
    pid->integral   = 0.0f;
    pid->error_prev = 0.0f;
    pid->output     = 0.0f;
}
```

---

### Task 2.2: kalman.c/h — 2D卡尔曼滤波器

**Files:**
- Create: `Project/User/kalman.h`
- Create: `Project/User/kalman.c`

- [ ] **Step 1: 写入 kalman.h**

```c
#ifndef KALMAN_H
#define KALMAN_H

#include "config.h"

typedef struct {
    float x[4];           /* State: [x, y, vx, vy] */
    float p[16];          /* Covariance: 4x4 flat */
    uint8_t ready;        /* Initialized flag */
    uint8_t init_cnt;     /* Confirmation counter */
} Kalman2D_t;

void kf_init(Kalman2D_t *kf);
void kf_predict(Kalman2D_t *kf, float dt);
void kf_update(Kalman2D_t *kf, float mx, float my);
void kf_reset(Kalman2D_t *kf);
float kf_get_x(const Kalman2D_t *kf);
float kf_get_y(const Kalman2D_t *kf);
float kf_get_vx(const Kalman2D_t *kf);
float kf_get_vy(const Kalman2D_t *kf);

#endif
```

- [ ] **Step 2: 写入 kalman.c**

```c
#include "kalman.h"
#include <string.h>

static void mat_mul_4x4_4x4(const float a[16], const float b[16], float c[16])
{
    for (int i = 0; i < 4; i++) {
        for (int j = 0; j < 4; j++) {
            c[i * 4 + j] = a[i * 4 + 0] * b[0 * 4 + j]
                         + a[i * 4 + 1] * b[1 * 4 + j]
                         + a[i * 4 + 2] * b[2 * 4 + j]
                         + a[i * 4 + 3] * b[3 * 4 + j];
        }
    }
}

void kf_init(Kalman2D_t *kf)
{
    memset(kf, 0, sizeof(Kalman2D_t));
    kf->p[0]  = 100.0f;  /* var_x */
    kf->p[5]  = 100.0f;  /* var_y */
    kf->p[10] = 50.0f;   /* var_vx */
    kf->p[15] = 50.0f;   /* var_vy */
}

void kf_predict(Kalman2D_t *kf, float dt)
{
    /* Predict state: x' = A * x */
    float x_new[4];
    x_new[0] = kf->x[0] + kf->x[2] * dt;
    x_new[1] = kf->x[1] + kf->x[3] * dt;
    x_new[2] = kf->x[2];
    x_new[3] = kf->x[3];

    kf->x[0] = x_new[0]; kf->x[1] = x_new[1];
    kf->x[2] = x_new[2]; kf->x[3] = x_new[3];

    /* Predict covariance: P' = A * P * Aᵀ + Q */
    float at[16] = { 1,0,0,0, 0,1,0,0, dt,0,1,0, 0,dt,0,1 };
    float q[16] = {0};
    q[0] = KF_Q_POS; q[5] = KF_Q_POS; q[10] = KF_Q_VEL; q[15] = KF_Q_VEL;

    float p_at[16], tmp[16];
    mat_mul_4x4_4x4(kf->p, at, tmp);
    mat_mul_4x4_4x4(at, tmp, p_at);
    for (int i = 0; i < 16; i++) kf->p[i] = p_at[i] + q[i];
}

void kf_update(Kalman2D_t *kf, float mx, float my)
{
    if (!kf->ready) {
        kf->x[0] = mx; kf->x[1] = my;
        kf->x[2] = 0;  kf->x[3] = 0;
        kf->ready = 1;
        return;
    }

    /* Innovation */
    float y0 = mx - kf->x[0];
    float y1 = my - kf->x[1];

    /* S = H*P*Hᵀ + R */
    float s00 = kf->p[0] + KF_R_X;
    float s01 = kf->p[1];
    float s10 = kf->p[4];
    float s11 = kf->p[5] + KF_R_Y;

    float det = s00 * s11 - s01 * s10;
    if (det < 0.0001f) det = 0.0001f;

    float inv_s00 =  s11 / det;
    float inv_s01 = -s01 / det;
    float inv_s10 = -s10 / det;
    float inv_s11 =  s00 / det;

    /* Kalman gain K = P*Hᵀ * inv(S) */
    float k00 = kf->p[0] * inv_s00 + kf->p[1] * inv_s10;
    float k01 = kf->p[0] * inv_s01 + kf->p[1] * inv_s11;
    float k10 = kf->p[4] * inv_s00 + kf->p[5] * inv_s10;
    float k11 = kf->p[4] * inv_s01 + kf->p[5] * inv_s11;
    float k20 = kf->p[8] * inv_s00 + kf->p[9] * inv_s10;
    float k21 = kf->p[8] * inv_s01 + kf->p[9] * inv_s11;
    float k30 = kf->p[12] * inv_s00 + kf->p[13] * inv_s10;
    float k31 = kf->p[12] * inv_s01 + kf->p[13] * inv_s11;

    /* Update state: x = x + K*y */
    kf->x[0] += k00 * y0 + k01 * y1;
    kf->x[1] += k10 * y0 + k11 * y1;
    kf->x[2] += k20 * y0 + k21 * y1;
    kf->x[3] += k30 * y0 + k31 * y1;

    /* Update covariance: P = (I - K*H) * P */
    float ikh[16] = {
        1 - k00, -k01, 0, 0,
        -k10, 1 - k11, 0, 0,
        -k20, -k21, 1, 0,
        -k30, -k31, 0, 1
    };
    float tmp[16];
    mat_mul_4x4_4x4(ikh, kf->p, tmp);
    for (int i = 0; i < 16; i++) kf->p[i] = tmp[i];
}

void kf_reset(Kalman2D_t *kf) { kf_init(kf); }
float kf_get_x(const Kalman2D_t *kf)  { return kf->x[0]; }
float kf_get_y(const Kalman2D_t *kf)  { return kf->x[1]; }
float kf_get_vx(const Kalman2D_t *kf) { return kf->x[2]; }
float kf_get_vy(const Kalman2D_t *kf) { return kf->x[3]; }
```

---

## Stage 3: 协议解析 + 追踪逻辑 + 主程序

### Task 3.1: protocol.c/h — UART帧解析/打包

**Files:**
- Create: `Project/User/protocol.h`
- Create: `Project/User/protocol.c`

- [ ] **Step 1: 写入 protocol.h**

```c
#ifndef PROTOCOL_H
#define PROTOCOL_H

#include "config.h"

typedef struct {
    uint8_t  valid;
    uint8_t  cls;
    uint16_t x, y, w, h;
    uint8_t  conf;           /* 0-100 */
} Detection_t;

typedef enum {
    STATE_IDLE      = 0,
    STATE_TRACKING  = 1,
    STATE_APPROACH  = 2,
    STATE_IN_RANGE  = 3,
    STATE_RETREAT   = 4
} TrackState_t;

uint8_t protocol_parse_frame(const uint8_t *buf, uint16_t len, Detection_t *det);
uint8_t protocol_build_motion(char *buf, uint16_t buf_size,
                               int16_t v_x, int16_t v_y, int16_t v_z);
const char* state_name(TrackState_t s);

#endif
```

- [ ] **Step 2: 写入 protocol.c**

```c
#include "protocol.h"
#include <stdlib.h>

uint8_t protocol_parse_frame(const uint8_t *buf, uint16_t len, Detection_t *det)
{
    det->valid = 0;
    if (len < 5 || buf[0] != '$' || buf[len-1] != '#') return 0;

    /* $N# = no target */
    if (buf[1] == 'N' && len == 3) return 0;

    /* $T,cls,x,y,w,h,conf# */
    if (buf[1] != 'T' || buf[2] != ',') return 0;

    const char *p = (const char*)buf + 3;
    char *end;
    det->cls  = (uint8_t)strtol(p, &end, 10);  p = end + 1;
    det->x    = (uint16_t)strtol(p, &end, 10); p = end + 1;
    det->y    = (uint16_t)strtol(p, &end, 10); p = end + 1;
    det->w    = (uint16_t)strtol(p, &end, 10); p = end + 1;
    det->h    = (uint16_t)strtol(p, &end, 10); p = end + 1;
    det->conf = (uint8_t)strtol(p, &end, 10);

    /* Validate ranges */
    if (det->x > IMG_WIDTH || det->y > IMG_HEIGHT) return 0;
    if (det->w == 0 || det->h == 0 ||
        det->w > IMG_WIDTH || det->h > IMG_HEIGHT) return 0;
    if (det->conf > 100) return 0;

    det->valid = 1;
    return 1;
}

uint8_t protocol_build_motion(char *buf, uint16_t buf_size,
                               int16_t v_x, int16_t v_y, int16_t v_z)
{
    int n = snprintf(buf, buf_size, "$M,%d,%d,%d#", v_x, v_y, v_z);
    return (n > 0 && n < (int)buf_size) ? 1 : 0;
}

const char* state_name(TrackState_t s)
{
    switch (s) {
        case STATE_IDLE:     return "IDLE";
        case STATE_TRACKING: return "TRACKING";
        case STATE_APPROACH: return "APPROACH";
        case STATE_IN_RANGE: return "IN_RANGE";
        case STATE_RETREAT:  return "RETREAT";
        default:             return "UNKNOWN";
    }
}
```

---

### Task 3.2: tracker.c/h — 追踪主逻辑

**Files:**
- Create: `Project/User/tracker.h`
- Create: `Project/User/tracker.c`

- [ ] **Step 1: 写入 tracker.h**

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
    Detection_t   last_det;
    uint32_t      last_det_ms;
    uint32_t      last_motion_ms;
    int16_t       servo_x_us;
    int16_t       servo_y_us;
    uint8_t       frame_confirm_cnt;
    uint8_t       last_cls;
    float         area_ratio;
} Tracker_t;

void tracker_init(Tracker_t *t);
void tracker_update(Tracker_t *t, const Detection_t *det, uint32_t now_ms,
                    char *motion_buf, uint16_t buf_size);

#endif
```

- [ ] **Step 2: 写入 tracker.c**

```c
#include "tracker.h"
#include "servo.h"
#include "uart_bridge.h"

void tracker_init(Tracker_t *t)
{
    kf_init(&t->kf);
    pid_init(&t->pid_x, PID_X_KP, PID_X_KI, PID_X_KD,
             PID_X_IMAX, PID_X_IMIN, PID_DEADBAND_PX);
    pid_init(&t->pid_y, PID_Y_KP, PID_Y_KI, PID_Y_KD,
             PID_Y_IMAX, PID_Y_IMIN, PID_DEADBAND_PX);
    t->state              = STATE_IDLE;
    t->last_det_ms        = 0;
    t->last_motion_ms     = 0;
    t->servo_x_us         = SERVO_CENTER_US;
    t->servo_y_us         = SERVO_CENTER_US;
    t->frame_confirm_cnt  = 0;
    t->last_cls           = 0xFF;
    t->area_ratio         = 1.0f;
    servo_center();
}

void tracker_update(Tracker_t *t, const Detection_t *det, uint32_t now_ms,
                    char *motion_buf, uint16_t buf_size)
{
    float area, ratio;
    int16_t v_x = 0;

    /* ---- Timeout check ---- */
    if (!det->valid) {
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
        protocol_build_motion(motion_buf, buf_size, 0, 0, 0);
        return;
    }

    /* ---- Frame confirmation ---- */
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

    /* ---- Kalman predict + update ---- */
    kf_predict(&t->kf, KF_DT);
    kf_update(&t->kf, (float)det->x, (float)det->y);

    float kx = kf_get_x(&t->kf);
    float ky = kf_get_y(&t->kf);

    /* ---- PID for gimbal ---- */
    float err_x = kx - IMG_CENTER_X;
    float err_y = ky - IMG_CENTER_Y;

    float out_x = pid_calc(&t->pid_x, err_x);
    float out_y = pid_calc(&t->pid_y, err_y);

    t->servo_x_us = (int16_t)(SERVO_CENTER_US + out_x);
    t->servo_y_us = (int16_t)(SERVO_CENTER_US + out_y);
    servo_set_x(t->servo_x_us);
    servo_set_y(t->servo_y_us);

    /* ---- Distance estimation ---- */
    area  = (float)(det->w * det->h);
    ratio = area / REF_AREA;
    t->area_ratio = ratio;

    /* ---- State machine with hysteresis ---- */
    switch (t->state) {
        case STATE_IDLE:
            t->state = STATE_TRACKING;
            LED_ON();
            break;
        case STATE_TRACKING:
            if (ratio < AREA_RATIO_FAR)
                t->state = STATE_APPROACH;
            else if (ratio > AREA_RATIO_NEAR)
                t->state = STATE_RETREAT;
            else
                t->state = STATE_IN_RANGE;
            break;
        case STATE_APPROACH:
            if (ratio > (AREA_RATIO_FAR + AREA_HYST_DOWN))
                t->state = STATE_IN_RANGE;
            break;
        case STATE_IN_RANGE:
            if (ratio < (AREA_RATIO_FAR - AREA_HYST_DOWN))
                t->state = STATE_APPROACH;
            else if (ratio > (AREA_RATIO_NEAR + AREA_HYST_DOWN))
                t->state = STATE_RETREAT;
            break;
        case STATE_RETREAT:
            if (ratio < (AREA_RATIO_NEAR - AREA_HYST_DOWN))
                t->state = STATE_IN_RANGE;
            break;
    }

    /* ---- Motion command ---- */
    switch (t->state) {
        case STATE_APPROACH: v_x =  FORWARD_SPEED; break;
        case STATE_RETREAT:  v_x = -RETREAT_SPEED; break;
        default:             v_x =  0;             break;
    }

    /* Send every 100ms or on state change */
    static TrackState_t last_sent_state = STATE_IDLE;
    if (t->state != last_sent_state ||
        (now_ms - t->last_motion_ms) >= 100) {
        protocol_build_motion(motion_buf, buf_size, v_x, 0, 0);
        last_sent_state = t->state;
        t->last_motion_ms = now_ms;
    } else {
        motion_buf[0] = '\0';
    }

    memcpy(&t->last_det, det, sizeof(Detection_t));
    t->last_det_ms = now_ms;
}
```

---

### Task 3.3: main.c — 系统主程序

**Files:**
- Create: `Project/User/main.c`

- [ ] **Step 1: 写入 main.c**

```c
#include "config.h"
#include "uart_bridge.h"
#include "servo.h"
#include "tracker.h"

volatile uint32_t g_systick_flag = 0;

static Tracker_t g_tracker;
static char     g_rx_line[UART_RX_BUF_SIZE];
static uint16_t g_rx_idx = 0;
static char     g_tx_buf[UART_TX_BUF_SIZE];

static void led_init(void)
{
    GPIO_InitTypeDef gpio;
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOE, ENABLE);
    gpio.GPIO_Pin   = LED_PIN;
    gpio.GPIO_Mode  = GPIO_Mode_OUT;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    gpio.GPIO_OType = GPIO_OType_PP;
    GPIO_Init(LED_PORT, &gpio);
    LED_OFF();
}

static void key_init(void)
{
    GPIO_InitTypeDef gpio;
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOE, ENABLE);
    gpio.GPIO_Pin  = KEY_PIN;
    gpio.GPIO_Mode = GPIO_Mode_IN;
    gpio.GPIO_PuPd = GPIO_PuPd_UP;
    GPIO_Init(KEY_PORT, &gpio);
}

static uint8_t key_pressed(void)
{
    return GPIO_ReadInputDataBit(KEY_PORT, KEY_PIN) == Bit_RESET;
}

static void systick_init(void)
{
    if (SysTick_Config(SystemCoreClock / 1000)) {
        while (1);
    }
}

int main(void)
{
    uint32_t now_ms = 0;

    SystemInit();
    SysTick->CTRL &= ~SysTick_CTRL_ENABLE_Msk;
    systick_init();

    led_init();
    key_init();
    servo_init();
    uart1_init(UART1_BAUDRATE);
    uart2_init(UART2_BAUDRATE);

    tracker_init(&g_tracker);
    memset(g_rx_line, 0, sizeof(g_rx_line));
    memset(g_tx_buf, 0, sizeof(g_tx_buf));

    DBG("=== Insect Tracker Ready ===\r\n");

    while (1) {
        /* Wait for SysTick (5ms) */
        while (!g_systick_flag);
        g_systick_flag = 0;
        now_ms += SYSTICK_PERIOD_MS;

        /* Read UART2 (YOLO data from PC/K230D) */
        Detection_t det;
        det.valid = 0;

        while (uart2_rx_available()) {
            uint8_t ch = uart2_read_byte();
            if (g_rx_idx < UART_RX_BUF_SIZE - 1) {
                g_rx_line[g_rx_idx++] = ch;
            }
            if (ch == '#') {
                g_rx_line[g_rx_idx] = '\0';
                protocol_parse_frame((uint8_t*)g_rx_line, g_rx_idx, &det);
                g_rx_idx = 0;
            }
            if (g_rx_line[0] != '$') {
                g_rx_idx = 0;
            }
        }

        /* Update tracker */
        tracker_update(&g_tracker, &det, now_ms, g_tx_buf, sizeof(g_tx_buf));

        /* Send motion command to ESP32 */
        if (g_tx_buf[0] == '$') {
            uart1_send_string(g_tx_buf);
        }

        /* Emergency stop on key press */
        static uint32_t key_debounce = 0;
        if (key_pressed()) {
            if (now_ms - key_debounce > 300) {
                key_debounce = now_ms;
                tracker_init(&g_tracker);
                protocol_build_motion(g_tx_buf, sizeof(g_tx_buf), 0, 0, 0);
                uart1_send_string(g_tx_buf);
                DBG("EMERGENCY STOP\r\n");
            }
        }

        /* LED heartbeat */
        if ((now_ms % 500) < 250) {
            TrackState_t s = g_tracker.state;
            if (s == STATE_IDLE) LED_OFF();
            else if (s == STATE_TRACKING) LED_TOG();
            else if (s == STATE_APPROACH)
                ((now_ms % 200) < 100) ? LED_ON() : LED_OFF();
            else if (s == STATE_IN_RANGE) LED_ON();
            else if (s == STATE_RETREAT)
                ((now_ms % 400) < 100) ? LED_ON() : LED_OFF();
        }
    }
}
```

---

## Stage 4: ESP32-S3 小车改造

### Task 4.1: app_tracking.c/h — 追踪组件（新建）

**Files:**
- Create: `04_uart1/components/APP/APP_TRACKING/app_tracking.h`
- Create: `04_uart1/components/APP/APP_TRACKING/app_tracking.c`
- Create: `04_uart1/components/APP/APP_TRACKING/CMakeLists.txt`

- [ ] **Step 1: 写入 app_tracking.h**

```c
#ifndef APP_TRACKING_H
#define APP_TRACKING_H

#include "bsp_config.h"

extern volatile uint8_t g_track_mode;

typedef struct {
    int16_t v_x, v_y, v_z;
    uint8_t valid;
} MotionCmd_t;

void app_tracking_init(void);
MotionCmd_t app_tracking_parse(const uint8_t *data, uint16_t len);
void app_tracking_task(void *arg);

#endif
```

- [ ] **Step 2: 写入 app_tracking.c**

```c
#include "app_tracking.h"
#include "app_motor.h"
#include "driver/uart.h"

#define TRACK_RX_BUF_SIZE 128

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
}

MotionCmd_t app_tracking_parse(const uint8_t *data, uint16_t len)
{
    MotionCmd_t cmd = {0};
    if (len < 8 || data[0] != '$' || data[len-1] != '#') return cmd;
    if (data[1] != 'M') return cmd;

    char buf[64];
    uint16_t copy_len = (len - 4) < 63 ? (len - 4) : 63;
    memcpy(buf, data + 3, copy_len);
    buf[copy_len] = '\0';

    char *tok = strtok(buf, ",");
    if (tok) cmd.v_x = atoi(tok);
    tok = strtok(NULL, ",");
    if (tok) cmd.v_y = atoi(tok);
    tok = strtok(NULL, ",");
    if (tok) cmd.v_z = atoi(tok);

    cmd.valid = 1;
    return cmd;
}

void app_tracking_task(void *arg)
{
    uint8_t rx_buf[TRACK_RX_BUF_SIZE];
    uint8_t line_buf[64];
    uint16_t line_idx = 0;

    while (1) {
        int n = uart_read_bytes(UART_NUM_2, rx_buf, sizeof(rx_buf),
                                pdMS_TO_TICKS(10));
        for (int i = 0; i < n; i++) {
            if (line_idx < sizeof(line_buf) - 1)
                line_buf[line_idx++] = rx_buf[i];

            if (rx_buf[i] == '#') {
                line_buf[line_idx] = '\0';
                MotionCmd_t cmd = app_tracking_parse(line_buf, line_idx);
                if (cmd.valid) {
                    if (!g_track_mode) {
                        g_track_mode = 1;
                        ESP_LOGI(TAG, "Switched to INSECT TRACK mode");
                    }
                    motion_car_control(cmd.v_x, cmd.v_y, cmd.v_z);
                }
                line_idx = 0;
            }
            if (line_buf[0] != '$') line_idx = 0;
        }
    }
}
```

- [ ] **Step 3: 写入 CMakeLists.txt**

```cmake
idf_component_register(SRCS "app_tracking.c"
                       INCLUDE_DIRS "."
                       REQUIRES driver esp_log)
```

---

### Task 4.2: 修改现有 ESP32 文件

**Files:**
- Modify: `04_uart1/components/CF/CONFIGURE/bsp_config.h`
- Modify: `04_uart1/main/main.c`
- Modify: `04_uart1/components/APP/IRTRACKING/app_irtracking.c`

- [ ] **Step 1: bsp_config.h — 在 `#endif` 前添加**

```c
/* -------- Tracking UART (from STM32F407) -------- */
#define TRACK_UART_PORT     UART_NUM_2
#define TRACK_UART_TX       GPIO_NUM_17
#define TRACK_UART_RX       GPIO_NUM_18
#define TRACK_UART_BAUDRATE 115200
```

- [ ] **Step 2: main/main.c — 添加头文件**

在 `#include` 区域添加:
```c
#include "app_tracking.h"
```

- [ ] **Step 3: main/main.c — 添加任务宏**

在 `KEY_TASK_PRIO` 之后:
```c
#define TRACK_TASK_STACK    3072
#define TRACK_TASK_PRIO     9
```

- [ ] **Step 4: main/main.c — app_main() 添加初始化**

在硬件初始化末尾（`bsp_uart_ir_init()` 之后）:
```c
app_tracking_init();
```

- [ ] **Step 5: main/main.c — 创建追踪任务**

在 `xTaskCreate(key_task, ...)` 之后:
```c
xTaskCreate(app_tracking_task, "tracking", TRACK_TASK_STACK, NULL,
            TRACK_TASK_PRIO, NULL);
```

- [ ] **Step 6: app_irtracking.c — 顶部添加**

```c
#include "app_tracking.h"
```

- [ ] **Step 7: app_irtracking.c — line_walking() 第一行（`static int8_t err` 之前）添加**

```c
    if (g_track_mode) return;
```

- [ ] **Step 8: 修改 APP CMakeLists.txt — 添加追踪组件**

在 `04_uart1/components/APP/CMakeLists.txt` 末尾:
```cmake
idf_component_register(SRCS "APP_TRACKING/app_tracking.c"
                       INCLUDE_DIRS "APP_TRACKING")
```

### Task 4.3: 编译 ESP32 项目

- [ ] **Step 1: 编译测试**

```bash
cd /d/Claude/Carmer/04_uart1
idf.py build
```

验证: 编译通过，生成 `build/04_uart.bin`

---

## Stage 5: PC端 Python 工具

### Task 5.1: requirements.txt

**Files:**
- Create: `tools/requirements.txt`

- [ ] **Step 1: 写入**

```
ultralytics>=8.0.0
pyserial>=3.5
opencv-python>=4.8.0
numpy>=1.24.0
```

- [ ] **Step 2: 安装依赖**

```bash
pip install -r tools/requirements.txt
```

### Task 5.2: insect_tracker.py — YOLO追踪主程序

**Files:**
- Create: `tools/insect_tracker.py`

- [ ] **Step 1: 写入完整代码**

```python
#!/usr/bin/env python3
"""
Insect Tracker — YOLOv8 detection + UART output to STM32F407.
Usage: python insect_tracker.py --port COM3
Press ESC to quit.
"""
import argparse, time, cv2, serial
from ultralytics import YOLO


class InsectTracker:
    def __init__(self, model_path='yolov8n.pt', serial_port=None,
                 baudrate=115200, camera_id=0, img_w=640, img_h=480,
                 conf_thresh=0.4):
        self.model = YOLO(model_path)
        self.img_w, self.img_h = img_w, img_h
        self.conf_thresh = conf_thresh
        self.serial = None
        self.frame_count = 0
        self.fps = 0.0
        self.fps_timer = time.time()

        if serial_port:
            try:
                self.serial = serial.Serial(serial_port, baudrate, timeout=0.1)
                print(f"[SERIAL] Opened {serial_port} @ {baudrate}")
            except Exception as e:
                print(f"[SERIAL] ERROR: {e}")

        self.cap = cv2.VideoCapture(camera_id)
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, img_w)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, img_h)
        if not self.cap.isOpened():
            raise RuntimeError(f"Cannot open camera {camera_id}")
        print(f"[CAMERA] {img_w}x{img_h}")

        self.last_no_target_sent = 0

    def send_tracking(self, det):
        if not self.serial: return
        frame = f"$T,{det['cls']},{det['x']},{det['y']},{det['w']},{det['h']},{det['conf']}#"
        self.serial.write(frame.encode())
        self.serial.flush()

    def send_no_target(self):
        if not self.serial: return
        now = time.time()
        if now - self.last_no_target_sent >= 0.5:
            self.serial.write(b"$N#")
            self.serial.flush()
            self.last_no_target_sent = now

    def select_best(self, detections):
        valid = [d for d in detections if d['conf'] >= self.conf_thresh * 100]
        return max(valid, key=lambda d: d['w'] * d['h']) if valid else None

    def run(self):
        print("[TRACKER] Running. ESC to quit.")
        while True:
            ret, frame = self.cap.read()
            if not ret: continue
            frame = cv2.resize(frame, (self.img_w, self.img_h))

            results = self.model(frame, verbose=False)
            detections = []

            if results and results[0].boxes:
                boxes = results[0].boxes
                for i in range(len(boxes)):
                    cls_id = int(boxes.cls[i].item())
                    conf   = boxes.conf[i].item()
                    xyxy   = boxes.xyxy[i].cpu().numpy()
                    x1, y1, x2, y2 = xyxy
                    w, h = x2 - x1, y2 - y1
                    cx, cy = int((x1+x2)/2), int((y1+y2)/2)

                    detections.append({
                        'cls': cls_id, 'x': cx, 'y': cy,
                        'w': int(w), 'h': int(h),
                        'conf': int(conf * 100)
                    })

                    cv2.rectangle(frame, (int(x1), int(y1)),
                                  (int(x2), int(y2)), (0, 255, 0), 2)
                    cv2.putText(frame, f"ID{cls_id} {conf:.2f}",
                                (int(x1), int(y1)-5),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0,255,0), 1)

            best = self.select_best(detections)
            if best:
                self.send_tracking(best)
                cv2.drawMarker(frame, (best['x'], best['y']),
                               (0, 0, 255), cv2.MARKER_CROSS, 20, 2)
                ratio = (best['w'] * best['h']) / 4800.0
                state = "IN_RANGE" if 0.3 <= ratio <= 2.0 else \
                        ("APPROACH" if ratio < 0.3 else "RETREAT")
                cv2.putText(frame, f"Ratio:{ratio:.2f} {state}",
                            (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7,
                            (255, 255, 0), 2)
            else:
                self.send_no_target()

            cv2.drawMarker(frame, (self.img_w//2, self.img_h//2),
                           (255, 0, 0), cv2.MARKER_CROSS, 15, 1)

            self.frame_count += 1
            if self.frame_count % 30 == 0:
                now = time.time()
                self.fps = 30.0 / (now - self.fps_timer)
                self.fps_timer = now
            cv2.putText(frame, f"FPS:{self.fps:.1f}",
                        (10, self.img_h-10),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0,255,255), 1)

            cv2.imshow('Insect Tracker', frame)
            if cv2.waitKey(1) == 27:
                break

        self.cleanup()

    def cleanup(self):
        if self.serial: self.serial.close()
        if self.cap: self.cap.release()
        cv2.destroyAllWindows()
        print("[TRACKER] Stopped.")


def main():
    parser = argparse.ArgumentParser(description='Insect Tracker')
    parser.add_argument('--port', '-p', default=None, help='Serial port')
    parser.add_argument('--baud', '-b', type=int, default=115200)
    parser.add_argument('--camera', '-c', type=int, default=0)
    parser.add_argument('--model', '-m', default='yolov8n.pt')
    parser.add_argument('--conf', type=float, default=0.4)
    args = parser.parse_args()
    tracker = InsectTracker(model_path=args.model, serial_port=args.port,
                            baudrate=args.baud, camera_id=args.camera,
                            conf_thresh=args.conf)
    tracker.run()


if __name__ == '__main__':
    main()
```

### Task 5.3: calibrate_gimbal.py + monitor.py

**Files:**
- Create: `tools/calibrate_gimbal.py`
- Create: `tools/monitor.py`

- [ ] **Step 1: calibrate_gimbal.py**

```python
#!/usr/bin/env python3
"""Gimbal calibration tool."""
import serial, argparse

def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--port', '-p', required=True)
    parser.add_argument('--baud', '-b', type=int, default=115200)
    args = parser.parse_args()
    ser = serial.Serial(args.port, args.baud, timeout=0.5)
    print("Commands: cx=N cy=N | test | quit")
    while True:
        cmd = input("> ").strip()
        if cmd == 'quit': break
        elif cmd == 'test':
            for us in range(500, 2501, 200):
                ser.write(f"$C,x,{us}#".encode())
                ser.flush()
                print(f"  X={us}us")
        elif cmd.startswith('cx='):
            ser.write(f"$C,cx,{cmd.split('=')[1]}#".encode())
        elif cmd.startswith('cy='):
            ser.write(f"$C,cy,{cmd.split('=')[1]}#".encode())
        ser.flush()
    ser.close()

if __name__ == '__main__':
    main()
```

- [ ] **Step 2: monitor.py**

```python
#!/usr/bin/env python3
"""Serial monitor for STM32F407 + ESP32 debug output."""
import serial, argparse
from datetime import datetime

def main():
    p = argparse.ArgumentParser()
    p.add_argument('--port', '-p', required=True)
    p.add_argument('--baud', '-b', type=int, default=115200)
    args = p.parse_args()
    ser = serial.Serial(args.port, args.baud, timeout=0.1)
    print(f"[{datetime.now():%H:%M:%S}] {args.port}")
    while True:
        line = ser.readline()
        if line:
            ts = datetime.now().strftime('%H:%M:%S.%f')[:-3]
            print(f"[{ts}] {line.decode('utf-8', errors='replace').rstrip()}")

if __name__ == '__main__':
    main()
```

---

## Stage 6: 集成测试

### Task 6.1: 单元测试（PC端算法验证）

- [ ] **Step 1: 编译测试**

```bash
gcc -std=c99 -Wall -Wextra -DDEBUG -IProject/User \
    Project/User/kalman.c Project/User/pid.c Project/User/protocol.c \
    test/test_algo.c -o test_algo -lm && ./test_algo
```

验证: 所有test PASS，输出 `ALL TESTS PASSED`

### Task 6.2: 硬件集成测试清单

- [ ] **Step 1**: 烧录STM32F407 → LED心跳闪烁 ✓
- [ ] **Step 2**: USB转TTL接USART2 → 发 `$T,0,320,240,80,60,85#` → 舵机微调 ✓
- [ ] **Step 3**: 发偏左坐标 `$T,0,100,240,80,60,85#` → X轴舵机右转 ✓
- [ ] **Step 4**: 发 `$N#` → 1秒后舵机归中 ✓
- [ ] **Step 5**: USART1接ESP32 → 发 `$M,500,0,0#` → 电机前进 ✓
- [ ] **Step 6**: 发小目标 `$T,0,320,240,10,8,85#` → 发 `$M,400,0,0#` (前进) ✓
- [ ] **Step 7**: 发大目标 `$T,0,320,240,500,400,85#` → 发 `$M,-250,0,0#` (后退) ✓
- [ ] **Step 8**: 运行 `python insect_tracker.py -p COM3` → 摄像头画面+检测框+云台动作 ✓
- [ ] **Step 9**: 遮挡摄像头 → $N#心跳 → 云台归中+车停 ✓
- [ ] **Step 10**: 按STM32急停键 → 云台归中+车停+LED灭 ✓

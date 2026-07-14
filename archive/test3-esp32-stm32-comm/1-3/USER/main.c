/**
 * ============================================================
 * STM32F407ZGT6 — 昆虫自动追踪云台 + 小车底盘综合控制系统
 * Insect Tracking Gimbal + Car Chassis Integrated Control
 * ============================================================
 *
 * 系统架构 / System Architecture:
 * ┌──────────┐    ┌─────────────────┐    ┌──────────────┐
 * │ OV5640   │───▸│ Jetson Orin Nano│───▸│ STM32F407    │
 * │ Camera   │    │ YOLOv5 + Kalman │    │ (本文件)      │
 * └──────────┘    │ + PID + SORT    │    │              │
 *                 └─────────────────┘    │ ┌──────────┐ │
 *                        │ UART3         │ │ Gimbal   │ │
 *                        │ AA BB协议     │ │ PID控制  │ │
 *                        ▼               │ └────┬─────┘ │
 *                 ┌──────────────┐       │      │PWM     │
 *                 │  STM32F407   │       │ ┌────▼─────┐ │
 *                 │  本文件       │       │ │ TIM1_CH1 │ │
 *                 │              │       │ │ PA8→Pan  │ │
 *                 │              │       │ │ TIM3_CH1 │ │
 *                 │              │       │ │ PA6→Tilt │ │
 *                 │              │       │ └──────────┘ │
 *                 │              │       │ ┌──────────┐ │
 *                 │              │       │ │ PB0→激光 │ │
 *                 │              │ UART2 │ └──────────┘ │
 *                 │              │──────▸│              │
 *                 └──────────────┘       └──────────────┘
 *                        │
 *                        │ AA BB 05 04 [vx vz] CKSUM FF
 *                        ▼
 *                 ┌──────────────┐
 *                 │ ESP32-S3     │
 *                 │ 小车底盘      │
 *                 │ (04_uart)    │
 *                 └──────────────┘
 *
 * 引脚分配 / Pin Assignments:
 *   PA8  → TIM1_CH1  → 舵机1 (水平/Pan) PWM信号
 *   PA6  → TIM3_CH1  → 舵机2 (俯仰/Tilt) PWM信号
 *   PB0  → GPIO_OUT  → 激光模块使能
 *   PA9  → USART1_TX → 调试串口 (printf)
 *   PA10 → USART1_RX → 调试串口
 *   PA2  → USART2_TX → ESP32-S3 小车底盘通信
 *   PA3  → USART2_RX → ESP32-S3 小车底盘通信 (可选)
 *   PB11 → USART3_RX → Jetson Orin Nano 接收
 *   PB10 → USART3_TX → Jetson Orin Nano 发送 (可选状态)
 *   PA0  → KEY0      → 手动云台回中
 *   PA1  → KEY1      → 系统就绪/解除
 *
 * FreeRTOS 任务 / Tasks:
 *   jetson_uart_task  (prio 9):  解析Jetson发来的AA BB协议帧
 *   gimbal_pid_task   (prio 10): PID云台舵机控制 @ 50Hz
 *   car_ctrl_task     (prio 8):  基于距离的小车底盘控制 @ 10Hz
 *   monitor_task      (prio 5):  系统状态监控与LED指示 @ 2Hz
 *
 * 通信协议 / Protocol (Jetson ↔ STM32):
 *   Frame: AA BB CMD LEN DATA[0..LEN-1] CHECKSUM FF
 *   CHECKSUM = (CMD + LEN + SUM(DATA)) & 0xFF
 *
 *   CMD 0x01 SET_ANGLES:  4 bytes = Pan(int16 BE) + Tilt(int16 BE)
 *                          单位 0.1°, 范围 ±900 (±90.0°)
 *   CMD 0x02 LASER_ON:    2 bytes = 持续时间(uint16 BE), 单位 ms
 *   CMD 0x03 LASER_OFF:   0 bytes
 *   CMD 0x04 HOME:        0 bytes, 云台回中 + 激光关
 *   CMD 0x05 TARGET_INFO: 6 bytes = dist_cm(uint16 BE) + x_px(int16 BE) + y_px(int16 BE)
 *                          提供目标距离和像素坐标供STM32决策
 *
 * 小车通信协议 / Car Protocol (STM32 → ESP32-S3):
 *   CMD 0x05 MOVE: 4 bytes = vx(int16 BE) + vz(int16 BE), 范围 ±1000
 *   vx>0:前进, vx<0:后退; vz>0:右转, vz<0:左转
 */

/* ================================================================
 *  Includes
 * ================================================================ */
#include "stm32f4xx.h"
#include "freertos.h"
#include "task.h"
#include "queue.h"
#include "timers.h"
#include "usart.h"
#include "sys.h"
#include "delay.h"
#include <stdio.h>
#include <string.h>
#include <math.h>

/* ================================================================
 *  系统配置常量 / System Configuration Constants
 * ================================================================ */

/* --- 云台机械参数 / Gimbal Mechanical Limits --- */
#define PAN_ANGLE_MIN        (-900)   /* -90.0° (0.1°单位) */
#define PAN_ANGLE_MAX        ( 900)   /* +90.0° */
#define TILT_ANGLE_MIN       (-450)   /* -45.0° */
#define TILT_ANGLE_MAX       ( 450)   /* +45.0° */
#define PAN_CENTER_PULSE_US  1500     /* 舵机中位脉宽 (us) */
#define TILT_CENTER_PULSE_US 1500
#define SERVO_MIN_PULSE_US   1000     /* 舵机最小脉宽 */
#define SERVO_MAX_PULSE_US   2000     /* 舵机最大脉宽 */
#define SERVO_PERIOD_US      20000    /* 50Hz = 20ms */

/* --- 距离阈值 (cm) / Distance Thresholds --- */
#define MAX_ENGAGE_RANGE_CM  150      /* 超过此距离小车必须前进 */
#define OPTIMAL_RANGE_CM     80       /* 最佳射程 */
#define MIN_SAFE_RANGE_CM    30       /* 低于此距离小车后退 */
#define RANGE_HYSTERESIS_CM  15       /* 迟滞区间防止振荡 */

/* --- PID 初始参数 / PID Initial Parameters --- */
#define PAN_KP               0.15f
#define PAN_KI               0.002f
#define PAN_KD               0.06f
#define TILT_KP              0.15f
#define TILT_KI              0.002f
#define TILT_KD              0.06f
#define PID_INTEGRAL_MAX     300.0f   /* 积分抗饱和上限 */
#define PID_OUTPUT_MAX       900.0f   /* 输出上限 (0.1°) */

/* --- 卡尔曼滤波参数 / Kalman Filter Parameters --- */
#define KALMAN_Q_PROCESS     0.05f    /* 过程噪声协方差 */
#define KALMAN_R_MEASURE     2.0f     /* 测量噪声协方差 */

/* --- 任务配置 / Task Configurations --- */
#define JETSON_UART_STACK    512
#define JETSON_UART_PRIO     9
#define GIMBAL_PID_STACK     512
#define GIMBAL_PID_PRIO      10
#define CAR_CTRL_STACK       384
#define CAR_CTRL_PRIO        8
#define MONITOR_STACK        256
#define MONITOR_PRIO         5

/* --- 小车移动速度 / Car Movement Speed --- */
#define CAR_SPEED_FORWARD    400
#define CAR_SPEED_BACKWARD   (-350)
#define CAR_SPEED_STOP       0

/* --- 超时保护 / Timeout Protection --- */
#define JETSON_TIMEOUT_MS    500
#define LASER_AUTOOFF_MS     500

/* --- 协议常量 / Protocol Constants --- */
#define FRAME_HEAD1          0xAA
#define FRAME_HEAD2          0xBB
#define FRAME_TAIL           0xFF
#define CMD_SET_ANGLES       0x01
#define CMD_LASER_ON         0x02
#define CMD_LASER_OFF        0x03
#define CMD_HOME             0x04
#define CMD_TARGET_INFO      0x05
#define MAX_FRAME_DATA_LEN   16

/* --- 调试开关 / Debug Switches --- */
#define DEBUG_ENABLE          1

#if DEBUG_ENABLE
  #define DEBUG_PRINTF(fmt, ...)  printf("[DEBUG] " fmt, ##__VA_ARGS__)
#else
  #define DEBUG_PRINTF(fmt, ...)  ((void)0)
#endif

/* ================================================================
 *  数据结构定义 / Data Structures
 * ================================================================ */

/**
 * @brief Jetson通信帧 / Jetson Communication Frame
 */
typedef struct {
    uint8_t cmd;
    uint8_t len;
    uint8_t data[MAX_FRAME_DATA_LEN];
} JetsonFrame;

/**
 * @brief 目标追踪信息 / Target Tracking Information
 *        从Jetson接收的目标状态，通过队列传递给各任务
 */
typedef struct {
    int16_t  pan_angle;       /* 目标水平角度 (0.1°) — CMD 0x01 */
    int16_t  tilt_angle;      /* 目标俯仰角度 (0.1°) — CMD 0x01 */
    uint16_t target_dist_cm;  /* 目标距离 (cm) — CMD 0x05 */
    int16_t  target_x_px;     /* 目标像素X坐标 — CMD 0x05 */
    int16_t  target_y_px;     /* 目标像素Y坐标 — CMD 0x05 */
    uint16_t laser_duration;  /* 激光持续时间 (ms), 0=不触发 — CMD 0x02 */
    uint8_t  cmd_received;    /* 收到的命令类型 */
    uint32_t timestamp_ms;    /* 接收时间戳 (用于超时检测) */
} TargetInfo;

/**
 * @brief 一维卡尔曼滤波器 / 1D Kalman Filter
 *        State: [position, velocity]
 */
typedef struct {
    float x_pos;     /* 位置估计 */
    float x_vel;     /* 速度估计 */
    float p11, p12;  /* 协方差矩阵 P[2][2] 元素 */
    float p21, p22;
    float q_proc;    /* 过程噪声 */
    float r_meas;    /* 测量噪声 */
} KalmanFilter1D;

/**
 * @brief PID 控制器 / PID Controller
 */
typedef struct {
    float kp, ki, kd;
    float setpoint;
    float integral;
    float prev_error;
    float output;
    float output_min;
    float output_max;
    float integral_max;
} PIDController;

/**
 * @brief 舵机状态 / Servo State
 */
typedef struct {
    int16_t  angle;      /* 当前角度 (0.1°) */
    uint16_t pulse_us;   /* 当前脉宽 (us) */
} ServoState;

/**
 * @brief 帧解析状态机 / Frame Parser State Machine
 */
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
 * @brief 小车运动指令 / Car Movement Command
 */
typedef struct {
    int16_t vx;
    int16_t vz;
} CarCommand;

/* ================================================================
 *  全局变量 / Global Variables
 * ================================================================ */

/* FreeRTOS 队列句柄 / Queue Handles */
static QueueHandle_t g_target_queue;    /* TargetInfo 队列 */
static QueueHandle_t g_car_cmd_queue;   /* CarCommand 队列 */

/* 系统状态 / System State */
static ServoState    g_pan_servo;
static ServoState    g_tilt_servo;
static uint32_t      g_last_jetson_ms;
static uint8_t       g_laser_on;
static uint32_t      g_laser_start_ms;
static uint16_t      g_laser_duration;
static uint8_t       g_system_armed;
static uint32_t      g_system_tick_ms;

/* ================================================================
 *  系统时间 / System Time
 * ================================================================ */

static uint32_t system_ms(void)
{
    return xTaskGetTickCount();
}

/* ================================================================
 *  底层硬件初始化 / Low-Level Hardware Initialization
 * ================================================================ */

/**
 * @brief LED 初始化 (PC13 — 板载LED, 低电平有效)
 */
static void LED_Init(void)
{
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOC, ENABLE);

    GPIO_InitTypeDef gpio;
    GPIO_StructInit(&gpio);
    gpio.GPIO_Pin   = GPIO_Pin_13;
    gpio.GPIO_Mode  = GPIO_Mode_OUT;
    gpio.GPIO_OType = GPIO_OType_PP;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    gpio.GPIO_PuPd  = GPIO_PuPd_NOPULL;
    GPIO_Init(GPIOC, &gpio);

    PCout(13) = 1;  /* LED off (active low) */
}

#define LED_ON()    (PCout(13) = 0)
#define LED_OFF()   (PCout(13) = 1)
#define LED_TOG()   (PCout(13) = !PCin(13))

/**
 * @brief 激光模块 GPIO 初始化 (PB0)
 */
static void Laser_Init(void)
{
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOB, ENABLE);

    GPIO_InitTypeDef gpio;
    GPIO_StructInit(&gpio);
    gpio.GPIO_Pin   = GPIO_Pin_0;
    gpio.GPIO_Mode  = GPIO_Mode_OUT;
    gpio.GPIO_OType = GPIO_OType_PP;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    gpio.GPIO_PuPd  = GPIO_PuPd_DOWN;
    GPIO_Init(GPIOB, &gpio);

    PBout(0) = 0;  /* 激光初始关闭 */
}

#define LASER_ON()   (PBout(0) = 1)
#define LASER_OFF()  (PBout(0) = 0)

/**
 * @brief 舵机 PWM 初始化
 *        TIM1_CH1 (PA8)  = Pan  舵机, 50Hz
 *        TIM3_CH1 (PA6)  = Tilt 舵机, 50Hz
 *        1us分辨率, 1000-2000us脉宽范围
 */
static void ServoPWM_Init(void)
{
    GPIO_InitTypeDef        gpio;
    TIM_TimeBaseInitTypeDef tim_base;
    TIM_OCInitTypeDef       tim_oc;

    /* ====== TIM1_CH1 (PA8) — Pan 舵机 ====== */
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOA, ENABLE);
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_TIM1, ENABLE);

    GPIO_StructInit(&gpio);
    gpio.GPIO_Pin   = GPIO_Pin_8;
    gpio.GPIO_Mode  = GPIO_Mode_AF;
    gpio.GPIO_OType = GPIO_OType_PP;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    gpio.GPIO_PuPd  = GPIO_PuPd_NOPULL;
    GPIO_Init(GPIOA, &gpio);
    GPIO_PinAFConfig(GPIOA, GPIO_PinSource8, GPIO_AF_TIM1);

    TIM_TimeBaseStructInit(&tim_base);
    tim_base.TIM_Prescaler     = 167;    /* 168MHz / 168 = 1MHz (1us/tick) */
    tim_base.TIM_Period        = 19999;  /* 1MHz / 20000 = 50Hz */
    tim_base.TIM_CounterMode   = TIM_CounterMode_Up;
    tim_base.TIM_ClockDivision = TIM_CKD_DIV1;
    TIM_TimeBaseInit(TIM1, &tim_base);

    TIM_OCStructInit(&tim_oc);
    tim_oc.TIM_OCMode      = TIM_OCMode_PWM1;
    tim_oc.TIM_OutputState = TIM_OutputState_Enable;
    tim_oc.TIM_Pulse       = PAN_CENTER_PULSE_US;
    tim_oc.TIM_OCPolarity  = TIM_OCPolarity_High;
    TIM_OC1Init(TIM1, &tim_oc);
    TIM_OC1PreloadConfig(TIM1, TIM_OCPreload_Enable);
    TIM_ARRPreloadConfig(TIM1, ENABLE);
    TIM_Cmd(TIM1, ENABLE);
    TIM_CtrlPWMOutputs(TIM1, ENABLE);  /* TIM1 高级定时器需要使能主输出 */

    /* ====== TIM3_CH1 (PA6) — Tilt 舵机 ====== */
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM3, ENABLE);

    GPIO_StructInit(&gpio);
    gpio.GPIO_Pin   = GPIO_Pin_6;
    gpio.GPIO_Mode  = GPIO_Mode_AF;
    gpio.GPIO_OType = GPIO_OType_PP;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    gpio.GPIO_PuPd  = GPIO_PuPd_NOPULL;
    GPIO_Init(GPIOA, &gpio);
    GPIO_PinAFConfig(GPIOA, GPIO_PinSource6, GPIO_AF_TIM3);

    TIM_TimeBaseStructInit(&tim_base);
    tim_base.TIM_Prescaler     = 167;    /* 168MHz / 168 = 1MHz */
    tim_base.TIM_Period        = 19999;
    tim_base.TIM_CounterMode   = TIM_CounterMode_Up;
    tim_base.TIM_ClockDivision = TIM_CKD_DIV1;
    TIM_TimeBaseInit(TIM3, &tim_base);

    TIM_OCStructInit(&tim_oc);
    tim_oc.TIM_OCMode      = TIM_OCMode_PWM1;
    tim_oc.TIM_OutputState = TIM_OutputState_Enable;
    tim_oc.TIM_Pulse       = TILT_CENTER_PULSE_US;
    tim_oc.TIM_OCPolarity  = TIM_OCPolarity_High;
    TIM_OC1Init(TIM3, &tim_oc);
    TIM_OC1PreloadConfig(TIM3, TIM_OCPreload_Enable);
    TIM_ARRPreloadConfig(TIM3, ENABLE);
    TIM_Cmd(TIM3, ENABLE);

    /* 初始化全局舵机状态 */
    g_pan_servo.angle    = 0;
    g_pan_servo.pulse_us = PAN_CENTER_PULSE_US;
    g_tilt_servo.angle   = 0;
    g_tilt_servo.pulse_us= TILT_CENTER_PULSE_US;
}

/**
 * @brief 设置舵机角度
 * @param servo  0=Pan(TIM1_CH1), 1=Tilt(TIM3_CH1)
 * @param angle  目标角度 (0.1° 单位, ±900 = ±90.0°)
 */
static void Servo_SetAngle(uint8_t servo, int16_t angle)
{
    int16_t  clamped;
    uint16_t pulse_us;
    uint16_t center_us;
    int16_t  angle_max_val;

    if (servo == 0) {
        /* Pan 舵机: ±90° */
        center_us    = PAN_CENTER_PULSE_US;
        angle_max_val = PAN_ANGLE_MAX;  /* 900 */
        if (angle < PAN_ANGLE_MIN) angle = PAN_ANGLE_MIN;
        if (angle > PAN_ANGLE_MAX) angle = PAN_ANGLE_MAX;
    } else {
        /* Tilt 舵机: ±45° */
        center_us    = TILT_CENTER_PULSE_US;
        angle_max_val = TILT_ANGLE_MAX;  /* 450 */
        if (angle < TILT_ANGLE_MIN) angle = TILT_ANGLE_MIN;
        if (angle > TILT_ANGLE_MAX) angle = TILT_ANGLE_MAX;
    }
    clamped = angle;

    /**
     * 角度→脉宽转换:
     *   center_us ±500us对应±angle_max_val (0.1°单位)
     *   pulse_us = center_us + (clamped * 500) / angle_max_val
     */
    pulse_us = (uint16_t)((int32_t)center_us +
                          ((int32_t)clamped * (int32_t)(SERVO_MAX_PULSE_US - SERVO_MIN_PULSE_US) / 2)
                          / (int32_t)angle_max_val);

    /* 硬件限幅 */
    if (pulse_us < SERVO_MIN_PULSE_US) pulse_us = SERVO_MIN_PULSE_US;
    if (pulse_us > SERVO_MAX_PULSE_US) pulse_us = SERVO_MAX_PULSE_US;

    /* 更新 TIM CCR */
    if (servo == 0) {
        TIM_SetCompare1(TIM1, pulse_us);
        g_pan_servo.angle    = clamped;
        g_pan_servo.pulse_us = pulse_us;
    } else {
        TIM_SetCompare1(TIM3, pulse_us);
        g_tilt_servo.angle   = clamped;
        g_tilt_servo.pulse_us= pulse_us;
    }
}

/**
 * @brief USART3 初始化 (PB10=TX, PB11=RX — Jetson通信)
 *        115200, 8N1, 中断接收
 */
static void Usart3_Init(unsigned int baud)
{
    GPIO_InitTypeDef  gpio;
    USART_InitTypeDef usart;
    NVIC_InitTypeDef  nvic;

    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOB, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_USART3, ENABLE);

    /* PB10 — USART3_TX */
    GPIO_StructInit(&gpio);
    gpio.GPIO_Pin   = GPIO_Pin_10;
    gpio.GPIO_Mode  = GPIO_Mode_AF;
    gpio.GPIO_OType = GPIO_OType_PP;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    gpio.GPIO_PuPd  = GPIO_PuPd_UP;
    GPIO_Init(GPIOB, &gpio);
    GPIO_PinAFConfig(GPIOB, GPIO_PinSource10, GPIO_AF_USART3);

    /* PB11 — USART3_RX */
    gpio.GPIO_Pin   = GPIO_Pin_11;
    gpio.GPIO_Mode  = GPIO_Mode_AF;
    gpio.GPIO_PuPd  = GPIO_PuPd_UP;
    GPIO_Init(GPIOB, &gpio);
    GPIO_PinAFConfig(GPIOB, GPIO_PinSource11, GPIO_AF_USART3);

    USART_StructInit(&usart);
    usart.USART_BaudRate            = baud;
    usart.USART_WordLength          = USART_WordLength_8b;
    usart.USART_StopBits            = USART_StopBits_1;
    usart.USART_Parity              = USART_Parity_No;
    usart.USART_Mode                = USART_Mode_Rx | USART_Mode_Tx;
    usart.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    USART_Init(USART3, &usart);

    USART_ITConfig(USART3, USART_IT_RXNE, ENABLE);
    USART_Cmd(USART3, ENABLE);

    NVIC_InitStructure.NVIC_IRQChannel                   = USART3_IRQn;
    NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority  = 1;
    NVIC_InitStructure.NVIC_IRQChannelSubPriority         = 0;
    NVIC_InitStructure.NVIC_IRQChannelCmd                 = ENABLE;
    NVIC_Init(&NVIC_InitStructure);
}

/**
 * @brief 按键初始化 (PA0=KEY0, PA1=KEY1)
 */
static void Key_Init(void)
{
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOA, ENABLE);

    GPIO_InitTypeDef gpio;
    GPIO_StructInit(&gpio);
    gpio.GPIO_Pin   = GPIO_Pin_0 | GPIO_Pin_1;
    gpio.GPIO_Mode  = GPIO_Mode_IN;
    gpio.GPIO_PuPd  = GPIO_PuPd_UP;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &gpio);
}

/**
 * @brief 读取按键 (带简单消抖)
 * @return 0=无按键, 1=KEY0, 2=KEY1
 */
static uint8_t Key_GetNum(void)
{
    if (PAin(0) == 0) {
        vTaskDelay(pdMS_TO_TICKS(20));
        if (PAin(0) == 0) return 1;
    }
    if (PAin(1) == 0) {
        vTaskDelay(pdMS_TO_TICKS(20));
        if (PAin(1) == 0) return 2;
    }
    return 0;
}

/* ================================================================
 *  卡尔曼滤波器 / Kalman Filter (1D)
 *  状态: [position, velocity]
 *  观测: [position]
 *  用于平滑Jetson传来的角度指令，减少噪声
 * ================================================================ */

static void Kalman_Init(KalmanFilter1D *kf, float q_proc, float r_meas)
{
    memset(kf, 0, sizeof(KalmanFilter1D));
    kf->p11    = 1.0f;
    kf->p22    = 1.0f;
    kf->q_proc = q_proc;
    kf->r_meas = r_meas;
}

/**
 * @brief 卡尔曼滤波更新 (Predict + Update)
 * @param kf      滤波器实例
 * @param measure 测量值 (来自Jetson的目标角度)
 * @param dt      时间间隔 (秒), 通常0.02s (50Hz)
 * @return 滤波后的位置估计
 */
static float Kalman_Update(KalmanFilter1D *kf, float measure, float dt)
{
    /* 保护 dt 在合理范围 */
    if (dt < 0.001f) dt = 0.02f;
    if (dt > 1.0f)   dt = 1.0f;

    /* ===== Predict 预测 ===== */
    /* 状态预测: x_pos += x_vel * dt */
    kf->x_pos += kf->x_vel * dt;

    /* 协方差预测: P = F*P*F' + Q, 其中 F = [1 dt; 0 1] */
    float p11_pred = kf->p11 + dt * kf->p21 +
                     dt * (kf->p21 + dt * kf->p22) + kf->q_proc;
    float p12_pred = kf->p12 + dt * kf->p22;
    float p21_pred = kf->p21 + dt * kf->p22;
    float p22_pred = kf->p22 + kf->q_proc;

    /* ===== Update 校正 ===== */
    /* H = [1, 0] — 只测量位置 */
    float S     = p11_pred + kf->r_meas;   /* 新息协方差 */
    float K_pos = p11_pred / S;            /* 位置卡尔曼增益 */
    float K_vel = p21_pred / S;            /* 速度卡尔曼增益 */

    /* 状态校正 */
    float innovation = measure - kf->x_pos;
    kf->x_pos += K_pos * innovation;
    kf->x_vel += K_vel * innovation;

    /* 协方差校正: P = (I - K*H) * P_pred */
    kf->p11 = (1.0f - K_pos) * p11_pred;
    kf->p12 = (1.0f - K_pos) * p12_pred;
    kf->p21 = p21_pred - K_vel * p11_pred;
    kf->p22 = p22_pred - K_vel * p12_pred;

    return kf->x_pos;
}

/* ================================================================
 *  PID 控制器 / PID Controller (位置式 + 抗积分饱和)
 * ================================================================ */

static void PID_Init(PIDController *pid, float kp, float ki, float kd,
                     float out_min, float out_max, float int_max)
{
    memset(pid, 0, sizeof(PIDController));
    pid->kp           = kp;
    pid->ki           = ki;
    pid->kd           = kd;
    pid->output_min   = out_min;
    pid->output_max   = out_max;
    pid->integral_max = int_max;
}

/**
 * @brief PID 控制更新
 * @param pid      控制器实例
 * @param setpoint 目标值
 * @param measured 实际测量值
 * @param dt       时间间隔 (秒)
 * @return PID 输出增量
 */
static float PID_Update(PIDController *pid, float setpoint, float measured, float dt)
{
    if (dt < 0.001f) dt = 0.02f;
    if (dt > 1.0f)   dt = 1.0f;

    pid->setpoint = setpoint;
    float error = setpoint - measured;

    /* P — 比例 */
    float p_term = pid->kp * error;

    /* I — 积分 (带限幅抗饱和) */
    pid->integral += error * dt;
    if (pid->integral >  pid->integral_max) pid->integral =  pid->integral_max;
    if (pid->integral < -pid->integral_max) pid->integral = -pid->integral_max;
    float i_term = pid->ki * pid->integral;

    /* D — 微分 */
    float derivative = (error - pid->prev_error) / dt;
    pid->prev_error  = error;
    float d_term = pid->kd * derivative;

    /* 合成输出 + 限幅 + 积分回退 */
    float output = p_term + i_term + d_term;
    if (output > pid->output_max) {
        output = pid->output_max;
        if (error > 0) pid->integral -= error * dt;  /* 条件积分回退 */
    }
    if (output < pid->output_min) {
        output = pid->output_min;
        if (error < 0) pid->integral -= error * dt;
    }

    pid->output = output;
    return output;
}

/* ================================================================
 *  帧解析器 / Binary Frame Parser
 *  与04_uart/app_vision.c 和 设计文档 保持一致的状态机
 * ================================================================ */

static int FrameParser_FeedByte(uint8_t b, JetsonFrame *out)
{
    static ParseState  state = S_HEAD1;
    static JetsonFrame pend;
    static uint8_t     idx  = 0;
    static uint8_t     chk  = 0;

    switch (state) {
    case S_HEAD1:
        if (b == FRAME_HEAD1) state = S_HEAD2;
        break;
    case S_HEAD2:
        state = (b == FRAME_HEAD2) ? S_CMD : S_HEAD1;
        break;
    case S_CMD:
        pend.cmd = b;
        chk      = b;
        state    = S_LEN;
        break;
    case S_LEN:
        pend.len = b;
        chk     += b;
        idx      = 0;
        state    = (b == 0) ? S_CHKSUM : S_DATA;
        break;
    case S_DATA:
        if (idx < MAX_FRAME_DATA_LEN) {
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
        if (b == FRAME_TAIL) {
            *out = pend;
            return 1;  /* 完整有效帧 */
        }
        break;
    }
    return 0;
}

/* ================================================================
 *  UART 发送函数 / UART Send Functions
 * ================================================================ */

static void UART_SendByte(USART_TypeDef *USARTx, uint8_t b)
{
    USART_SendData(USARTx, b);
    while (USART_GetFlagStatus(USARTx, USART_FLAG_TC) == RESET);
}

/**
 * @brief 通过USART2向ESP32-S3小车发送移动指令
 *        帧格式: AA BB 05 04 [vx_H vx_L vz_H vz_L] CKSUM FF
 *        这与04_uart项目中app_vision.c的接收格式完全匹配
 */
static void Car_SendMove(int16_t vx, int16_t vz)
{
    uint8_t buf[10];
    uint8_t chk;

    buf[0] = FRAME_HEAD1;         /* AA */
    buf[1] = FRAME_HEAD2;         /* BB */
    buf[2] = CMD_TARGET_INFO;     /* 05 — ESP32端识别为MOVE命令 */
    buf[3] = 4;                   /* LEN = 4 */
    buf[4] = (uint8_t)((vx >> 8) & 0xFF);  /* vx 高字节 (大端) */
    buf[5] = (uint8_t)(vx & 0xFF);         /* vx 低字节 */
    buf[6] = (uint8_t)((vz >> 8) & 0xFF);  /* vz 高字节 (大端) */
    buf[7] = (uint8_t)(vz & 0xFF);         /* vz 低字节 */

    /* CHECKSUM = (CMD + LEN + DATA) & 0xFF */
    chk = buf[2] + buf[3] + buf[4] + buf[5] + buf[6] + buf[7];
    buf[8] = chk & 0xFF;
    buf[9] = FRAME_TAIL;         /* FF */

    for (int i = 0; i < 10; i++) {
        UART_SendByte(USART2, buf[i]);
    }
}

/* ================================================================
 *  大端字节序转换 / Big-Endian Conversion Helpers
 * ================================================================ */

static int16_t BE2I16(uint8_t hi, uint8_t lo)
{
    return (int16_t)(((uint16_t)hi << 8) | (uint16_t)lo);
}

static uint16_t BE2U16(uint8_t hi, uint8_t lo)
{
    return (uint16_t)(((uint16_t)hi << 8) | (uint16_t)lo);
}

/* ================================================================
 *  Jetson帧处理 / Process Decoded Frames → TargetInfo Queue
 * ================================================================ */

static void ProcessJetsonFrame(const JetsonFrame *f)
{
    TargetInfo info;
    memset(&info, 0, sizeof(info));
    info.cmd_received = f->cmd;
    info.timestamp_ms = system_ms();

    switch (f->cmd) {
    case CMD_SET_ANGLES:  /* 0x01 — 云台角度指令 */
        if (f->len >= 4) {
            info.pan_angle  = BE2I16(f->data[0], f->data[1]);  /* 大端 */
            info.tilt_angle = BE2I16(f->data[2], f->data[3]);
        }
        break;

    case CMD_LASER_ON:  /* 0x02 — 激光开启 + 持续时间 */
        if (f->len >= 2) {
            info.laser_duration = BE2U16(f->data[0], f->data[1]);
        }
        break;

    case CMD_LASER_OFF:  /* 0x03 — 激光关闭 */
        info.laser_duration = 0;
        break;

    case CMD_HOME:  /* 0x04 — 云台回中 + 激光关 */
        info.pan_angle      = 0;
        info.tilt_angle     = 0;
        info.laser_duration = 0;
        break;

    case CMD_TARGET_INFO:  /* 0x05 — 目标距离 + 像素坐标 */
        if (f->len >= 6) {
            info.target_dist_cm = BE2U16(f->data[0], f->data[1]);
            info.target_x_px    = BE2I16(f->data[2], f->data[3]);
            info.target_y_px    = BE2I16(f->data[4], f->data[5]);
        }
        break;

    default:
        DEBUG_PRINTF("Unknown CMD: 0x%02X\r\n", f->cmd);
        return;
    }

    /* 入队 (非阻塞; 队列满则丢弃最旧帧) */
    if (xQueueSendToBack(g_target_queue, &info, 0) != pdPASS) {
        TargetInfo dummy;
        (void)xQueueReceive(g_target_queue, &dummy, 0);
        (void)xQueueSendToBack(g_target_queue, &info, 0);
    }
}

/* ================================================================
 *  USART3 接收中断 (环形缓冲区)
 * ================================================================ */

#define RX_BUF_SIZE 256
static volatile uint8_t  rx_buf[RX_BUF_SIZE];
static volatile uint16_t rx_wr = 0;
static volatile uint16_t rx_rd = 0;

void USART3_IRQHandler(void)
{
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;

    if (USART_GetITStatus(USART3, USART_IT_RXNE) != RESET) {
        uint8_t  byte = (uint8_t)USART_ReceiveData(USART3);
        uint16_t next = (rx_wr + 1) % RX_BUF_SIZE;

        if (next != rx_rd) {
            rx_buf[rx_wr] = byte;
            rx_wr = next;
            g_last_jetson_ms = system_ms();
        }
        USART_ClearITPendingBit(USART3, USART_IT_RXNE);
    }
    portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
}

/* ================================================================
 *  USART2 中断 (接收ESP32反馈，当前仅作清理)
 * ================================================================ */

void USART2_IRQHandler(void)
{
    if (USART_GetITStatus(USART2, USART_IT_RXNE) != RESET) {
        (void)USART_ReceiveData(USART2);
        USART_ClearITPendingBit(USART2, USART_IT_RXNE);
    }
}

/* ================================================================
 *  FreeRTOS 任务实现 / Task Implementations
 * ================================================================ */

/**
 * Task A: Jetson UART 接收解析 (prio 9)
 *         从环形缓冲区读取字节，喂入帧解析器状态机
 */
static void JetsonUartTask(void *arg)
{
    JetsonFrame frame;
    uint8_t     first_byte_logged = 0;

    DEBUG_PRINTF("Jetson UART Task started (UART3 @ 115200)\r\n");

    while (1) {
        while (rx_rd != rx_wr) {
            uint8_t byte = rx_buf[rx_rd];
            rx_rd = (rx_rd + 1) % RX_BUF_SIZE;

            if (!first_byte_logged) {
                DEBUG_PRINTF("Jetson online (first: 0x%02X)\r\n", byte);
                first_byte_logged = 1;
            }

            if (FrameParser_FeedByte(byte, &frame)) {
                ProcessJetsonFrame(&frame);
            }
        }
        vTaskDelay(pdMS_TO_TICKS(10));  /* ~100Hz 轮询 */
    }
}

/**
 * Task B: 云台 PID 控制 (prio 10, 精确50Hz)
 *         卡尔曼滤波平滑目标角度 → PID计算增量 → 更新舵机PWM
 */
static void GimbalPIDTask(void *arg)
{
    TargetInfo     target;
    PIDController  pid_pan, pid_tilt;
    KalmanFilter1D kf_pan, kf_tilt;
    float          pan_target    = 0.0f;
    float          tilt_target   = 0.0f;
    float          pan_current   = 0.0f;
    float          tilt_current  = 0.0f;
    TickType_t     last_wake;

    /* 初始化PID (两轴独立) */
    PID_Init(&pid_pan,  PAN_KP,  PAN_KI,  PAN_KD,
             -PID_OUTPUT_MAX, PID_OUTPUT_MAX, PID_INTEGRAL_MAX);
    PID_Init(&pid_tilt, TILT_KP, TILT_KI, TILT_KD,
             -PID_OUTPUT_MAX, PID_OUTPUT_MAX, PID_INTEGRAL_MAX);

    /* 初始化卡尔曼滤波器 (两轴独立) */
    Kalman_Init(&kf_pan,  KALMAN_Q_PROCESS, KALMAN_R_MEASURE);
    Kalman_Init(&kf_tilt, KALMAN_Q_PROCESS, KALMAN_R_MEASURE);

    DEBUG_PRINTF("Gimbal PID Task started @ 50Hz\r\n");

    last_wake = xTaskGetTickCount();

    while (1) {
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(20));  /* 精确50Hz */

        /* ---- 检查Jetson通信超时 ---- */
        uint32_t age_ms = system_ms() - g_last_jetson_ms;
        if (age_ms > JETSON_TIMEOUT_MS && g_system_armed) {
            /* 通信丢失 → 云台缓慢回中 */
            pan_target  *= 0.95f;
            tilt_target *= 0.95f;
            if (fabsf(pan_target)  < 0.5f) pan_target  = 0.0f;
            if (fabsf(tilt_target) < 0.5f) tilt_target = 0.0f;
        }

        /* ---- 从队列读取最新目标 (非阻塞, 取最新值) ---- */
        while (xQueueReceive(g_target_queue, &target, 0) == pdPASS) {
            g_last_jetson_ms = target.timestamp_ms;

            if (target.cmd_received == CMD_SET_ANGLES ||
                target.cmd_received == CMD_HOME) {
                pan_target  = (float)target.pan_angle  / 10.0f;  /* 0.1°→度 */
                tilt_target = (float)target.tilt_angle / 10.0f;
            }
        }

        /* ---- Pan轴: 卡尔曼滤波 → PID → 舵机 ---- */
        float pan_filt  = Kalman_Update(&kf_pan,  pan_target,  0.02f);
        float pan_delta = PID_Update(&pid_pan, pan_filt, pan_current, 0.02f);
        pan_current    += pan_delta;

        if (pan_current > (float)PAN_ANGLE_MAX / 10.0f)
            pan_current = (float)PAN_ANGLE_MAX / 10.0f;
        if (pan_current < (float)PAN_ANGLE_MIN / 10.0f)
            pan_current = (float)PAN_ANGLE_MIN / 10.0f;

        /* ---- Tilt轴: 卡尔曼滤波 → PID → 舵机 ---- */
        float tilt_filt  = Kalman_Update(&kf_tilt, tilt_target,  0.02f);
        float tilt_delta = PID_Update(&pid_tilt, tilt_filt, tilt_current, 0.02f);
        tilt_current    += tilt_delta;

        if (tilt_current > (float)TILT_ANGLE_MAX / 10.0f)
            tilt_current = (float)TILT_ANGLE_MAX / 10.0f;
        if (tilt_current < (float)TILT_ANGLE_MIN / 10.0f)
            tilt_current = (float)TILT_ANGLE_MIN / 10.0f;

        /* 更新舵机PWM (转换为0.1°单位) */
        Servo_SetAngle(0, (int16_t)(pan_current  * 10.0f));
        Servo_SetAngle(1, (int16_t)(tilt_current * 10.0f));
    }
}

/**
 * Task C: 小车底盘控制 (prio 8, 10Hz)
 *         距离决策: 太远→前进, 太近→后退, 合适→保持
 *         激光管理: 按时自动关闭
 */
static void CarCtrlTask(void *arg)
{
    TargetInfo  target;
    CarCommand  car_cmd;
    uint16_t    current_dist  = OPTIMAL_RANGE_CM;
    uint8_t     target_valid  = 0;
    TickType_t  last_wake;
    uint32_t    target_age_ms;

    /* 初始状态: 停车 */
    car_cmd.vx = CAR_SPEED_STOP;
    car_cmd.vz = 0;

    DEBUG_PRINTF("Car Control Task started @ 10Hz\r\n");

    last_wake = xTaskGetTickCount();

    while (1) {
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(100));  /* 10Hz */

        /* ---- 获取最新目标信息 ---- */
        while (xQueueReceive(g_target_queue, &target, 0) == pdPASS) {
            if (target.cmd_received == CMD_TARGET_INFO) {
                current_dist = target.target_dist_cm;
                target_valid = 1;
            }
            /* 激光指令 */
            if (target.laser_duration > 0 && g_system_armed) {
                LASER_ON();
                g_laser_on        = 1;
                g_laser_start_ms  = system_ms();
                g_laser_duration  = target.laser_duration;
                DEBUG_PRINTF("LASER ON (%dms)\r\n", target.laser_duration);
            }
            if (target.cmd_received == CMD_LASER_OFF) {
                LASER_OFF();
                g_laser_on = 0;
                DEBUG_PRINTF("LASER OFF\r\n");
            }
        }

        /* ---- 激光自动关闭 ---- */
        if (g_laser_on) {
            if ((system_ms() - g_laser_start_ms) >= g_laser_duration) {
                LASER_OFF();
                g_laser_on = 0;
            }
        }

        /* ---- 目标超时判定 ---- */
        target_age_ms = system_ms() - g_last_jetson_ms;
        if (target_age_ms > 1000) {
            target_valid = 0;
        }

        /* ---- 距离决策 (带迟滞) ---- */
        if (!target_valid || !g_system_armed) {
            car_cmd.vx = CAR_SPEED_STOP;
            car_cmd.vz = 0;
        }
        else if (current_dist > MAX_ENGAGE_RANGE_CM + RANGE_HYSTERESIS_CM) {
            /* >165cm → 前进 */
            car_cmd.vx = CAR_SPEED_FORWARD;
            car_cmd.vz = 0;
        }
        else if (current_dist < MIN_SAFE_RANGE_CM - RANGE_HYSTERESIS_CM) {
            /* <15cm → 后退 */
            car_cmd.vx = CAR_SPEED_BACKWARD;
            car_cmd.vz = 0;
        }
        else if (current_dist <= MAX_ENGAGE_RANGE_CM &&
                 current_dist >= MIN_SAFE_RANGE_CM) {
            /* 在射程内 → 停车 */
            car_cmd.vx = CAR_SPEED_STOP;
            car_cmd.vz = 0;
        }
        /* else: 在迟滞区间内, 保持上次指令不变 */

        /* ---- 发送到ESP32小车 ---- */
        Car_SendMove(car_cmd.vx, car_cmd.vz);

        /* 更新队列供监控任务读取 */
        (void)xQueueOverwrite(g_car_cmd_queue, &car_cmd);
    }
}

/**
 * Task D: 系统监控 (prio 5, 2Hz)
 *         LED指示, 系统健康, 按键处理, 定期状态报告
 */
static void MonitorTask(void *arg)
{
    CarCommand car_cmd;
    uint32_t   last_blink = 0;

    DEBUG_PRINTF("Monitor Task started @ 2Hz\r\n");

    /* 启动延迟 → 等待所有子系统初始化 */
    vTaskDelay(pdMS_TO_TICKS(1000));
    g_system_armed = 1;
    DEBUG_PRINTF("=== SYSTEM ARMED ===\r\n");

    /* 初始化car_cmd */
    car_cmd.vx = 0;
    car_cmd.vz = 0;

    while (1) {
        vTaskDelay(pdMS_TO_TICKS(500));  /* 2Hz */

        uint32_t now        = system_ms();
        uint32_t jetson_age = now - g_last_jetson_ms;

        /* 读取小车状态 (非阻塞) */
        (void)xQueuePeek(g_car_cmd_queue, &car_cmd, 0);

        /* ---- LED 状态指示 ---- */
        if (!g_system_armed) {
            LED_OFF();
        }
        else if (g_laser_on) {
            /* 激光发射 → 快速闪烁 100ms */
            if (now - last_blink > 100) { LED_TOG(); last_blink = now; }
        }
        else if (jetson_age > JETSON_TIMEOUT_MS) {
            /* Jetson超时 → 慢闪 500ms */
            if (now - last_blink > 500) { LED_TOG(); last_blink = now; }
        }
        else if (car_cmd.vx != 0) {
            /* 小车移动中 → 常亮 */
            LED_ON();
        }
        else {
            /* 正常追踪 → 双闪 750ms */
            if (now - last_blink > 750) { LED_TOG(); last_blink = now; }
        }

        /* ---- 按键处理 ---- */
        uint8_t key = Key_GetNum();
        if (key == 1) {
            /* KEY0: 手动云台回中 */
            DEBUG_PRINTF("KEY0: HOME gimbal\r\n");
            Servo_SetAngle(0, 0);
            Servo_SetAngle(1, 0);
            LASER_OFF();
            g_laser_on = 0;
        }
        else if (key == 2) {
            /* KEY1: 切换系统就绪 */
            g_system_armed = !g_system_armed;
            DEBUG_PRINTF("KEY1: System %s\r\n",
                        g_system_armed ? "ARMED" : "DISARMED");
            if (!g_system_armed) {
                Car_SendMove(0, 0);
                LASER_OFF();
                g_laser_on = 0;
            }
        }

        /* ---- 定期状态报告 ---- */
        DEBUG_PRINTF("[STS] Pan=%d.%d° Tilt=%d.%d° Laser=%s Armed=%s "
                     "CarVx=%d JetsonAge=%lums\r\n",
                    g_pan_servo.angle / 10,
                    (g_pan_servo.angle >= 0 ?
                     g_pan_servo.angle % 10 : (-g_pan_servo.angle) % 10),
                    g_tilt_servo.angle / 10,
                    (g_tilt_servo.angle >= 0 ?
                     g_tilt_servo.angle % 10 : (-g_tilt_servo.angle) % 10),
                    g_laser_on ? "ON" : "OFF",
                    g_system_armed ? "YES" : "NO",
                    car_cmd.vx,
                    (unsigned long)jetson_age);
    }
}

/* ================================================================
 *  启动任务 / Startup Task (一次性: 创建子任务后自删除)
 * ================================================================ */
#define STARTUP_STACK 256
#define STARTUP_PRIO  3

static void StartupTask(void *arg)
{
    DEBUG_PRINTF("\r\n");
    DEBUG_PRINTF("========================================\r\n");
    DEBUG_PRINTF(" Insect Tracking Gimbal + Car Control\r\n");
    DEBUG_PRINTF(" STM32F407ZGT6 @ 168MHz\r\n");
    DEBUG_PRINTF(" FreeRTOS + Standard Peripheral Library\r\n");
    DEBUG_PRINTF("========================================\r\n");

    /* 创建 FreeRTOS 队列 */
    g_target_queue  = xQueueCreate(10, sizeof(TargetInfo));
    g_car_cmd_queue = xQueueCreate(1,  sizeof(CarCommand));

    if (g_target_queue == NULL || g_car_cmd_queue == NULL) {
        DEBUG_PRINTF("FATAL: Queue create failed!\r\n");
        while (1);
    }

    /* 创建4个核心任务 (高优先级先创建) */
    xTaskCreate(GimbalPIDTask,  "gimbal_pid", GIMBAL_PID_STACK, NULL,
                GIMBAL_PID_PRIO,  NULL);
    xTaskCreate(JetsonUartTask, "jetson_uart",JETSON_UART_STACK, NULL,
                JETSON_UART_PRIO, NULL);
    xTaskCreate(CarCtrlTask,    "car_ctrl",   CAR_CTRL_STACK, NULL,
                CAR_CTRL_PRIO,   NULL);
    xTaskCreate(MonitorTask,    "monitor",    MONITOR_STACK, NULL,
                MONITOR_PRIO,    NULL);

    DEBUG_PRINTF("All 4 tasks created. Deleting startup.\r\n");

    vTaskDelete(NULL);  /* 启动任务自删除 */
}

/* ================================================================
 *  main() — 程序入口 / Program Entry Point
 * ================================================================ */
int main(void)
{
    /* 中断优先级分组: 4位抢占优先级, 0位子优先级 */
    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_4);

    /* ---- 硬件初始化 ---- */
    LED_Init();
    LED_OFF();

    Laser_Init();                          /* PB0 → 激光模块 */
    Usart1_Init(115200);                   /* PA9/PA10 → 调试串口 printf */
    Usart2_Init(115200);                   /* PA2/PA3  → ESP32-S3 小车通信 */
    Usart3_Init(115200);                   /* PB10/PB11 → Jetson Orin Nano */
    ServoPWM_Init();                       /* TIM1_CH1(PA8), TIM3_CH1(PA6) */
    Key_Init();                            /* PA0, PA1 → 按键 */

    g_last_jetson_ms = system_ms();

    /* ---- 创建启动任务 → 由它创建其余任务 ---- */
    xTaskCreate(StartupTask, "startup", STARTUP_STACK, NULL, STARTUP_PRIO, NULL);

    DEBUG_PRINTF("Starting FreeRTOS scheduler...\r\n");

    vTaskStartScheduler();

    /* 调度器不应返回 */
    while (1) {
    }
}

# 全向移动小车目标追踪系统

## 项目简介

本项目是一个**双MCU架构**的全向移动目标追踪系统。系统分为两部分：

- **STM32F407** — 视觉追踪主控，负责摄像头图像采集/目标检测、卡尔曼滤波、PID 云台控制、追踪策略决策
- **ESP32-S3** — 底盘运动控制器，负责接收运动指令、麦克纳姆轮解算、I2C 电机驱动、安全看门狗

两者通过 UART（115200bps）以自定义 `$` 帧协议进行通信。

---

## 硬件清单

### 主板

| 模块 | 型号 | 说明 |
|------|------|------|
| 视觉主控 | **STM32F407** (STM32F40_41xxx) | Cortex-M4, 168MHz, 512KB SRAM, 1MB Flash |
| 底盘控制 | **ESP32-S3** (DNESP32S3 开发板) | 双核 Xtensa LX7, 240MHz, 512KB SRAM |

### 外设模块

| 模块 | 接口 | 说明 |
|------|------|------|
| 摄像头 | OV5640 (DCMI) | 500万像素, 用于 onboard 模式色块追踪 |
| 2轴舵机云台 | TIM PWM | X轴(PA0/TIM2_CH1), Y轴(PE11/TIM1_CH2), 50Hz |
| 麦克纳姆轮底盘 | I2C (地址 0x26) | 4通道电机驱动模组 |
| LED | PC13 | 板载用户LED, 低电平亮 |
| BOOT 按键 | ESP32-S3 GPIO0 | 底盘启停切换 |
| 模式按键 | STM32 PA15 | AI/Onboard 模式切换 |

### 接线说明

#### STM32 ↔ ESP32 UART 互联

```
STM32 USART1              ESP32-S3 UART2
  PA9  (TX) ---------------> GPIO18 (RX)
  PA10 (RX) <--------------- GPIO16 (TX)
  GND  --------------------- GND (共地!)
```

#### STM32 ↔ PC/K230D (YOLO 数据)

```
STM32 USART2
  PA2 (TX)  ---> PC/K230D RX
  PA3 (RX)  <--- PC/K230D TX
```

---

## 软件架构

```
Car_Move_test4/
├── 1-3/                          # STM32F407 视觉追踪工程
│   ├── USER/                     # 用户应用层
│   │   ├── main.c                # 主循环 (FreeRTOS 200Hz)
│   │   ├── tracker.c/.h          # 追踪核心逻辑 (状态机/策略)
│   │   ├── blob_tracker.c/.h     # HSV 色块检测 (onboard 模式)
│   │   ├── kalman.c/.h           # 2D 卡尔曼滤波器
│   │   ├── pid.c/.h              # PID 控制器 (X/Y 双轴)
│   │   ├── servo.c/.h            # 舵机 PWM 驱动
│   │   ├── protocol.c/.h         # 通信协议解析/组包
│   │   ├── uart_bridge.c/.h      # UART 桥接驱动
│   │   ├── ov5640.c/.h           # OV5640 DCMI 摄像头驱动
│   │   ├── watchdog.c/.h         # 独立看门狗
│   │   ├── error.c/.h            # 错误码管理
│   │   └── config.h              # 系统参数配置
│   ├── CORE/                     # CMSIS 启动文件
│   ├── FWLIB/                    # STM32F4xx 标准外设库
│   ├── SYSTEM/                   # 系统层 (delay/sys/usart)
│   └── FREERTOS/                 # FreeRTOS 内核 + 移植
│
├── 04_uart1/                     # ESP32-S3 底盘控制工程
│   ├── main/main.c               # 主程序 (3个FreeRTOS任务)
│   └── components/
│       ├── APP/
│       │   ├── APP_CHASSIS/      # 底盘运动控制 (麦克纳姆轮)
│       │   ├── APP_MOTOR/        # 电机抽象层
│       │   ├── APP_TRACKING/     # UART 指令解析
│       │   └── APP_USART/        # UART 驱动
│       ├── BSP/
│       │   ├── BSP_I2C/          # I2C 总线驱动
│       │   ├── BSP_MOTOR/        # 电机 I2C 寄存器驱动
│       │   ├── BSP_UART/         # UART 硬件驱动
│       │   ├── KEY/              # 按键驱动
│       │   └── LED/              # LED 驱动
│       └── CF/CONFIGURE/
│           └── bsp_config.h      # ESP32 引脚/参数配置
│
└── Project/                      # Keil/EIDE 工程文件
    ├── .eide/eide.yml            # EIDE 工程配置
    └── README.md                 # 本说明文件
```

---

## 通信协议

波特率 **115200**，帧格式 `$<TYPE><数据>#`

| 帧类型 | 格式 | 方向 | 说明 |
|--------|------|------|------|
| `$T` | `$T,cls,x,y,w,h,conf#` | PC→STM32 | YOLO 目标检测结果 |
| `$N` | `$N#` | PC→STM32 | 无目标心跳 |
| `$M` | `$M,v_x,v_y,v_z#` | STM32→ESP32 | 运动指令 (3字段, 旧版) |
| `$O` | `$O,v_x,v_y,v_z,rot#` | STM32→ESP32 | 全向运动指令 (4字段) |
| `$S` | `$S,bat_mv,err,state#` | ESP32→STM32 | 底盘状态反馈 |
| `$C` | `$C,param,value#` | STM32→ESP32 | 在线参数配置 |
| `$D` | `$D,msg#` | 双向 | 调试输出 |
| `$E` | `$E,code#` | 双向 | 错误报告 |

### 运动指令字段说明 ($O)

| 字段 | 含义 | 范围 | 说明 |
|------|------|------|------|
| `v_x` | 前后速度 | -1000 ~ +1000 | 正值前进 |
| `v_y` | 左右速度 | -1000 ~ +1000 | 正值右移 |
| `v_z` | 垂直/保留 | 0 | 保留 |
| `rot` | 旋转速度 | -1000 ~ +1000 | 正值右转 |

---

## 追踪工作流程

```
┌──────────┐    $T/$N     ┌──────────────┐    $O/$M     ┌──────────────┐
│ PC/K230D │ ──────────> │  STM32F407   │ ──────────> │   ESP32-S3   │
│  (YOLO)  │             │  视觉追踪     │             │   底盘控制    │
│          │             │              │  <───────── │              │
│          │             │  云台PID控制  │    $S       │  麦克纳姆轮  │
│          │             │  2轴舵机PWM   │  状态反馈    │  I2C电机驱动 │
└──────────┘             └──────────────┘             └──────────────┘
                                │
                                │ DCMI
                         ┌──────┴──────┐
                         │   OV5640    │
                         │ (onboard模式)│
                         └─────────────┘
```

### 追踪状态机

```
IDLE ──(检测到目标)──> TRACKING ──(面积适中)──> IN_RANGE
  ^                       │                        │
  │                       │ (面积太小)              │ (太近)
  └───(超时无目标)────────┘──> APPROACH ────────────┘──> RETREAT
```

- **IDLE**: 无目标，舵机归中
- **TRACKING**: 锁定目标，云台 + 底盘协同跟踪
- **APPROACH**: 目标太远，前进接近
- **IN_RANGE**: 距离合适，保持
- **RETREAT**: 目标太近，后退

---

## 编译与烧录

### STM32F407 工程

**开发环境**: Keil MDK 5 或 [EIDE](https://em-ide.com) (VSCode 插件)

**依赖**:
- Keil.STM32F4xx_DFP.2.14.0 (芯片包)
- ARM Compiler 5 (AC5)

**编译步骤 (EIDE)**:
1. 用 VSCode 打开 `Project/` 目录
2. 确保已安装 EIDE 插件
3. 在 EIDE 面板中选择目标 `Temple`
4. 点击 Build 编译
5. 使用 ST-Link + OpenOCD 烧录（起始地址 `0x08000000`）

**关键编译宏**:
- `STM32F40_41xxx`
- `USE_STDPERIPH_DRIVER`

### ESP32-S3 工程

**开发环境**: ESP-IDF v5.x

**编译步骤**:
```bash
cd 04_uart1
idf.py set-target esp32s3
idf.py build
idf.py -p <串口号> flash monitor
```

**关键配置** (可通过 `idf.py menuconfig` 修改):
- I2C 总线频率: 100kHz (默认)
- UART 波特率: 115200
- FreeRTOS 任务优先级: track_uart(9) / chassis_ctl(10) / key(5)

---

## ESP32-S3 运行说明

1. **上电**: LED 亮起，等待指令
2. **启动追踪**: STM32 发送第一个 `$O` 运动指令后，底盘自动激活
3. **手动启停**: 按 ESP32-S3 的 **BOOT 按键** 可手动切换底盘启停状态
4. **安全停止**: 
   - 收到全零速度指令立即停止
   - 超过 1 秒无新指令自动紧急停止（看门狗超时）
5. **LED 指示**:
   - LED 灭 → 底盘运行中
   - LED 亮 → 底盘停止

---

## 在线参数配置

通过 `$C` 帧可在运行时调整参数（无需重新编译）:

| 参数ID | 名称 | 默认值 | 说明 |
|--------|------|--------|------|
| 0 | KF_Q_POS | 0.01 | 卡尔曼位置过程噪声 |
| 1 | KF_Q_VEL | 0.1 | 卡尔曼速度过程噪声 |
| 2 | KF_R_X | 5.0 | X 观测噪声 |
| 3 | KF_R_Y | 5.0 | Y 观测噪声 |
| 4 | RATIO_FAR | 0.15 | 判定"太远"的面积比 |
| 5 | RATIO_NEAR | 25.0 | 判定"太近"的面积比 |
| 6 | PID_PROFILE | 0 | PID 参数方案 |
| 7 | SERVO_X_CENTER | 1500 | X 舵机中位值(us) |
| 8 | SERVO_Y_CENTER | 1500 | Y 舵机中位值(us) |
| 9 | TRACK_MODE | 0 | 追踪模式: 0=AI(YOLO) 1=Onboard |
| 10 | AREA_REF | 4800 | 参考面积 (1m处, px²) |
| 11-16 | HSV_H/S/V_MIN/MAX | - | HSV 色块检测阈值 |

---

## 追踪模式

### AI 模式 (TRACK_MODE=0, 默认)
- 外部 AI 处理器 (PC/K230D) 通过 UART2 发送 YOLO 检测结果 (`$T` 帧)
- STM32 接收后进行卡尔曼滤波 + PID 控制
- 适用于复杂场景、多目标识别

### Onboard 模式 (TRACK_MODE=1)
- STM32 直接从 OV5640 摄像头采集图像 (DCMI)
- 使用 HSV 色彩空间进行色块检测 (blob tracking)
- 无需外部处理器，独立运行
- 调整 HSV 阈值以匹配目标颜色

---

## 常见问题

### Q: ESP32 电机不转？
1. 检查 I2C 接线 (SCL=GPIO4, SDA=GPIO5)
2. 确认电机驱动板已供电
3. 查看串口日志有无 I2C 写错误 (error 259 表示超时)
4. 确认底盘已激活 (收到运动指令或按 BOOT 键)

### Q: STM32 与 ESP32 通信失败？
1. **共地！** 两块板子的 GND 必须相连
2. 检查 TX/RX 交叉连接 (STM32 TX → ESP32 RX, STM32 RX → ESP32 TX)
3. 确认双方波特率均为 115200
4. 用 USB-TTL 模块分别测试两端的 UART 输出

### Q: 舵机不动作？
1. 检查舵机电源 (需独立 5V 供电，勿从 STM32 3.3V 取电)
2. 确认 PWM 引脚未与其他外设冲突 (PA15 与 JTAG 复用)
3. 验证定时器配置: TIM2 CH1=PA0, TIM1 CH2=PE11, 50Hz

---

## 调试

开启 `DEBUG` 宏编译即可输出调试信息:
```c
#define DEBUG   // 在 config.h 中取消注释
```

日志会通过 USART1 输出（与 ESP32 通信共用，调试时注意区分）。亦可使用 `$D` 帧发送结构化调试消息。

---

## 版本历史

| 版本 | 日期 | 更新内容 |
|------|------|----------|
| v1.0 | 2025-06 | 初始版本: STM32追踪 + ESP32底盘控制 |
| v2.0 | 2026-06 | 全向运动协议 $O、在线参数配置 $C、双模式追踪、看门狗安全机制 |

---

## 开发者

Git 用户: luxun

项目路径: `Car_Move_test4/`

工具链: Keil MDK (ARM Compiler 5) + ESP-IDF + EIDE (VSCode)

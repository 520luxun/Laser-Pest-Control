# ESP32-S3 智能小车固件项目文档（04_uart）

版本：v2.0  
日期：2026-06-12  
平台：ESP32-S3 (ALIENTEK DNESP32S3)  
框架：ESP-IDF 5.4.4

---

## 目录

1. [项目概述](#1-项目概述)
2. [文件结构](#2-文件结构)
3. [硬件引脚映射](#3-硬件引脚映射)
4. [组件详解](#4-组件详解)
   - [CF — 配置层](#cf--配置层)
   - [BSP — 板级驱动层](#bsp--板级驱动层)
   - [APP — 应用逻辑层](#app--应用逻辑层)
   - [main — 主入口](#main--主入口)
5. [通信协议](#5-通信协议)
6. [任务架构](#6-任务架构)
7. [操作模式](#7-操作模式)
8. [构建与烧录](#8-构建与烧录)
9. [使用说明](#9-使用说明)
10. [扩展与调试](#10-扩展与调试)

---

## 1. 项目概述

本固件运行在 ESP32-S3（正点原子 DNESP32S3 开发板）上，实现一台**三模式智能小车**：

| 模式 | 说明 | 传感器 |
|------|------|--------|
| **MODE_LINE_TRACK** | 8 通道红外循迹，PID 自主跟随黑线 | IR 传感器阵列 (UART1) |
| **MODE_IR_REMOTE** | 红外遥控手动驾驶 | VS1838B 红外接收头 (RMT) |
| **MODE_VISION** | Jetson 视觉跟随，接收上位机运动指令 | Jetson Orin Nano (UART2) |

三种模式通过 BOOT 按钮长按（>=2s）循环切换：**循迹 → 遥控 → 视觉 → 循迹**。

小车使用 **I2C 四路电机驱动模块**（地址 0x26），支持 5 种电机/底盘类型的参数校准，带编码器反馈读取能力。

---

## 2. 文件结构

```
04_uart/
├── CMakeLists.txt                          # 顶层项目定义（排除 esp_lcd）
├── sdkconfig                               # ESP-IDF 配置（ESP32-S3, 双核）
├── partitions-16MiB.csv                    # 16MB Flash 分区表
│
├── main/
│   ├── CMakeLists.txt                      # main 组件注册
│   └── main.c                              # 入口 + 模式管理 + 任务创建
│
├── components/
│   ├── CF/                                 # 配置层（纯头文件组件）
│   │   ├── CMakeLists.txt
│   │   └── CONFIGURE/
│   │       └── bsp_config.h                # ★ 所有引脚/参数宏定义
│   │
│   ├── BSP/                                # 板级驱动层（BSP）
│   │   ├── CMakeLists.txt
│   │   ├── LED/          led.c/h           # GPIO LED 驱动
│   │   ├── KEY/          key.c/h           # BOOT 按钮轮询驱动
│   │   ├── EXIT/         exit.c/h          # 外部中断驱动（与 key 互斥）
│   │   ├── BSP_I2C/      bsp_i2c.c/h       # I2C 主机驱动
│   │   ├── BSP_MOTOR/    bsp_motor_iic.c/h # 四路电机 I2C 驱动
│   │   ├── BSP_UART/     bsp_uart.c/h      # 两路 UART 驱动
│   │   └── BSP_IR_REMOTE/ bsp_ir_remote.c/h # NEC 红外遥控 RMT 驱动
│   │
│   └── APP/                                # 应用逻辑层
│       ├── CMakeLists.txt
│       ├── APP_MOTOR/    app_motor.c/h      # 运动控制（差速计算）
│       ├── APP_USART/    app_usart.c/h      # IR 传感器帧解析
│       ├── IRTRACKING/   app_irtracking.c/h # PID 循迹算法
│       ├── APP_IR_REMOTE/ app_ir_remote.c/h # 红外遥控应用
│       └── APP_VISION/   app_vision.c/h     # Jetson 视觉跟随
│
├── 1.设计文档.md                            # 昆虫追踪系统总设计
├── 2.Jetson端仅接摄像头实施方案.md            # Jetson 端开发路线
└── esp32_vision_follow.md                   # ESP32 视觉跟随接入方案
```

### 依赖层次

```
┌─────────────────────────────────────────┐
│  main.c  (入口、模式切换、任务管理)       │
├─────────────────────────────────────────┤
│  APP 层                                 │
│  ├── app_irtracking.c  (PID 循迹)       │
│  ├── app_ir_remote.c   (红外遥控)       │
│  ├── app_vision.c      (视觉跟随)       │
│  ├── app_usart.c       (IR 帧解析)      │
│  └── app_motor.c       (运动控制)       │
├─────────────────────────────────────────┤
│  BSP 层                                 │
│  ├── bsp_uart.c        (UART 驱动)      │
│  ├── bsp_motor_iic.c   (电机 I2C)       │
│  ├── bsp_i2c.c         (I2C 主机)       │
│  ├── bsp_ir_remote.c   (NEC 红外)       │
│  ├── key.c / led.c     (按钮/LED)      │
│  └── exit.c            (外部中断)       │
├─────────────────────────────────────────┤
│  CF 层 (纯头文件)                       │
│  └── bsp_config.h      (引脚/参数)     │
└─────────────────────────────────────────┘
```

---

## 3. 硬件引脚映射

| 外设 | 引脚 | 协议 | 参数 |
|------|------|------|------|
| 电机驱动 I2C SCL | GPIO4 | I2C | 100 kHz |
| 电机驱动 I2C SDA | GPIO5 | I2C | 从机地址 0x26 |
| IR 循迹传感器 TX | GPIO35 | UART1 | 115200, 8N1 |
| IR 循迹传感器 RX | GPIO36 | UART1 | 115200, 8N1 |
| Jetson 视觉 TX | GPIO17 | UART2 | 115200, 8N1 |
| Jetson 视觉 RX | GPIO18 | UART2 | 115200, 8N1 |
| 红外遥控接收头 | GPIO2 | RMT | 38kHz 载波, NEC 协议 |
| BOOT 按钮 | GPIO0 | GPIO 输入 | 上拉, 低电平有效 |
| 状态 LED | GPIO1 | GPIO 输出 | 低电平点亮 |

> **注意**：Jetson ↔ ESP32-S3 同为 3.3V TTL 电平，可直连，无需电平转换。

---

## 4. 组件详解

### CF — 配置层

#### [bsp_config.h](components/CF/CONFIGURE/bsp_config.h)

**作用**：全项目唯一的硬件配置头文件。所有引脚定义、外设参数、电机反相标志、底盘类型集中在此处。

**关键宏定义**：

```c
/* ---- I2C ---- */
#define I2C_SCL_GPIO        GPIO_NUM_4
#define I2C_SDA_GPIO        GPIO_NUM_5
#define I2C_MASTER_PORT     I2C_NUM_0
#define I2C_MASTER_FREQ     100000      // 100 kHz

/* ---- UART1 (IR 传感器) ---- */
#define IR_UART_PORT        UART_NUM_1
#define IR_UART_TX          GPIO_NUM_35
#define IR_UART_RX          GPIO_NUM_36
#define IR_UART_BAUDRATE    115200

/* ---- UART2 (Jetson 视觉) ---- */
#define JETSON_UART_PORT    UART_NUM_2
#define JETSON_UART_TX      GPIO_NUM_17
#define JETSON_UART_RX      GPIO_NUM_18
#define JETSON_UART_BAUD    115200
#define VISION_AUTOSTOP_MS  500     // 通信超时自动停车

/* ---- RMT (红外遥控) ---- */
#define IR_REMOTE_GPIO      GPIO_NUM_2

/* ---- 电机 ---- */
#define INV_M1              0   // 0=正常, 1=反转
#define INV_M2              0
#define INV_M3              0
#define INV_M4              0
#define MOTOR_TYPE          2   // 1:520 2:310 3:encoder_TT 4:TT_reduction 5:L-type_520
```

**如何使用**：
- 修改引脚：直接改对应宏值
- 修改电机转向：将对应 `INV_Mx` 设为 1
- 切换电机类型：改 `MOTOR_TYPE` 值 (1-5)

---

### BSP — 板级驱动层

#### 1. LED 驱动 ([led.c/h](components/BSP/LED/))

**作用**：GPIO1 上的 LED 控制。

| 函数/宏 | 签名 | 说明 |
|----------|------|------|
| `led_init()` | `void led_init(void)` | 初始化 GPIO1 为输出，初始状态关闭 |
| `LED(x)` | 宏 | `LED(0)` 点亮, `LED(1)` 关闭 |
| `LED_TOGGLE()` | 宏 | 翻转 LED 状态 |

> LED 为低电平有效：`LED(0)` = 亮, `LED(1)` = 灭。

#### 2. 按键驱动 ([key.c/h](components/BSP/KEY/))

**作用**：BOOT 按钮（GPIO0）的轮询式按键检测，含消抖。

| 函数 | 签名 | 说明 |
|------|------|------|
| `key_init()` | `void key_init(void)` | 配置 GPIO0 为上拉输入 |
| `key_scan(mode)` | `uint8_t key_scan(uint8_t mode)` | mode=0 单次触发; mode=1 连续触发 |

**使用示例**：
```c
uint8_t key = key_scan(0);  // 只报告边沿触发
if (key == BOOT_PRES) {
    // 按钮刚按下
}
```

> ⚠️ `key.c` 和 `exit.c` 都使用 GPIO0，二者互斥，不能同时启用。

#### 3. 外部中断驱动 ([exit.c/h](components/BSP/EXIT/))

**作用**：GPIO0 中断驱动方式（替代 key.c），ISR 中翻转 LED。

> 当前项目使用 `key.c`（轮询方式），`exit.c` 未编译进项目。

#### 4. I2C 主机驱动 ([bsp_i2c.c/h](components/BSP/BSP_I2C/))

**作用**：I2C 总线抽象层，专用于电机驱动模块通信。

| 函数 | 签名 | 说明 |
|------|------|------|
| `bsp_i2c_init()` | `int bsp_i2c_init(void)` | 初始化 I2C 总线，添加 0x26 从机 |
| `bsp_i2c_write()` | `int bsp_i2c_write(dev_addr, reg_addr, len, data)` | 向寄存器写数据 |
| `bsp_i2c_read()` | `int bsp_i2c_read(dev_addr, reg_addr, len, buf)` | 从寄存器读数据 |

**特点**：
- 读写错误日志有频率限制（每个寄存器地址每秒最多报一次）
- `dev_addr` 参数保留但实际忽略，始终使用固定 0x26

#### 5. 电机 I2C 驱动 ([bsp_motor_iic.c/h](components/BSP/BSP_MOTOR/))

**作用**：四路电机驱动模块的寄存器级接口。

**寄存器映射**：

| 寄存器 | 地址 | 类型 | 说明 |
|--------|------|------|------|
| `MOTOR_TYPE_REG` | 0x01 | 写 | 电机类型 |
| `MOTOR_DEADZONE_REG` | 0x02 | 写 | 死区值 (uint16) |
| `MOTOR_PLUSE_LINE_REG` | 0x03 | 写 | 编码器线数 (uint16) |
| `MOTOR_PLUSE_PHASE_REG` | 0x04 | 写 | 编码器相数 (uint16) |
| `WHEEL_DIA_REG` | 0x05 | 写 | 轮子直径 (float, 4字节) |
| `SPEED_CONTROL_REG` | 0x06 | 写 | 速度控制 (4×int16, 8字节) |
| `PWM_CONTROL_REG` | 0x07 | 写 | PWM 直控 (4×int16, 8字节) |
| `READ_TEN_M1_REG~M4` | 0x10-13 | 读 | 10ms 编码器增量 |
| `READ_ALLHIGH_M1_REG~M4` | 0x20-27 | 读 | 编码器绝对位置 |

| 函数 | 签名 | 说明 |
|------|------|------|
| `motor_iic_init()` | `void motor_iic_init(void)` | 初始化 I2C |
| `control_speed(m1,m2,m3,m4)` | `void control_speed(int16_t,...)` | 速度控制（会应用 INV_Mx） |
| `control_pwm(m1,m2,m3,m4)` | `void control_pwm(int16_t,...)` | PWM 直控（不应用 INV_Mx） |
| `set_motor_type(data)` | `void set_motor_type(uint8_t)` | 设置电机类型 |
| `set_motor_deadzone(data)` | `void set_motor_deadzone(uint16_t)` | 设置死区 |
| `set_pluse_line(data)` | `void set_pluse_line(uint16_t)` | 设置编码器线数 |
| `set_pluse_phase(data)` | `void set_pluse_phase(uint16_t)` | 设置编码器相数 |
| `set_wheel_dis(data)` | `void set_wheel_dis(float)` | 设置轮径 |
| `read_10ms_encoder()` | `void read_10ms_encoder(void)` | 读取增量编码值 → `Encoder_Offset[]` |
| `read_all_encoder()` | `void read_all_encoder(void)` | 读取绝对编码值 → `Encoder_Now[]` |

**全局变量**：
- `int Encoder_Offset[4]` — 10ms 内编码器增量
- `int Encoder_Now[4]` — 编码器绝对位置

#### 6. UART 驱动 ([bsp_uart.c/h](components/BSP/BSP_UART/))

**作用**：两路 UART 的硬件初始化与读写。

**UART 分配**：

| 功能 | 端口 | 引脚 | 波特率 | RX 缓冲区 |
|------|------|------|--------|-----------|
| IR 循迹传感器 | UART1 | TX=GPIO35, RX=GPIO36 | 115200 | 1024 字节 |
| Jetson 视觉 | UART2 | TX=GPIO17, RX=GPIO18 | 115200 | 256 字节 |

| 函数 | 签名 | 说明 |
|------|------|------|
| `bsp_uart_ir_init()` | `void ...(void)` | 初始化 UART1 |
| `bsp_uart_ir_send()` | `void ...(data, len)` | UART1 发送 |
| `bsp_uart_ir_read_byte()` | `int ...(byte, timeout_ms)` | UART1 单字节读取 |
| `bsp_jetson_uart_init()` | `void ...(void)` | 初始化 UART2 |

#### 7. 红外遥控 RMT 驱动 ([bsp_ir_remote.c/h](components/BSP/BSP_IR_REMOTE/))

**作用**：NEC 红外遥控协议的接收与解码。使用 RMT 外设 + ISR 任务通知。

**数据结构**：
```c
typedef struct {
    uint16_t address;   // 16 位地址
    uint8_t  command;   // 8 位命令码
    bool     repeat;    // 是否为重复码
    bool     valid;     // 校验通过
} nec_frame_t;
```

| 函数 | 签名 | 说明 |
|------|------|------|
| `bsp_ir_remote_init()` | `void ...(void)` | 初始化 RMT RX 通道 |
| `bsp_ir_remote_receive()` | `int ...(nec_frame_t*)` | 阻塞式接收一帧 |
| `bsp_ir_remote_drain()` | `void ...(void)` | 丢弃一帧（清空缓存） |

**支持的 NEC 命令码** (正点原子遥控器)：
0x45=POWER, 0x46=UP, 0x15=DOWN, 0x44=LEFT, 0x43=RIGHT, 0x40=OK, 数字键 0-9 等。

---

### APP — 应用逻辑层

#### 1. 运动控制 ([app_motor.c/h](components/APP/APP_MOTOR/))

**作用**：将整车运动指令（前/后/旋转）转换为四路电机速度。

| 函数 | 签名 | 说明 |
|------|------|------|
| `set_motor_config(type)` | `void set_motor_config(int type)` | 按底盘类型配置电机参数 |
| `motion_car_control(vx,vy,vz)` | `void motion_car_control(int16_t,...)` | **核心接口**：差速转向计算 |

**运动模型**：
```
rear_L  = front_L = v_x + (v_z/1000 × CAR_APB)
rear_R  = front_R = v_x - (v_z/1000 × CAR_APB)

CAR_APB = 188.0  (半轴距，mm)
```

- `v_x`：前进/后退速度，范围 [-1000, 1000]
- `v_y`：横向平移速度（当前未使用，置 0）
- `v_z`：旋转速度，范围 [-2000, 2000]（/1000 后转为弧度因子）

**调用方**：
- `app_irtracking.c` 的 `line_walking()`
- `app_vision.c` 的 `jetson_uart_task()`

> `app_ir_remote.c` 不调用此函数，而是直接调用 `control_speed()`（需单独处理方向校正）。

#### 2. IR 传感器帧解析 ([app_usart.c/h](components/APP/APP_USART/))

**作用**：解析 IR 循迹传感器发来的 UART 数据帧。

**帧格式**：
```
$D,1:0,2:1,3:0,4:1,5:0,6:1,7:0,8:1#     ← 数字模式（带 xN: 前缀）
$D,0,1,0,1,0,1,0,1#                       ← 数字模式（不带前缀）
$A,1:1234,2:567,...#                      ← 模拟模式
```

| 函数 | 签名 | 说明 |
|------|------|------|
| `deal_ir_usart(rx_byte)` | `void deal_ir_usart(uint8_t)` | 逐字节状态机，检测 `$...#` 帧边界 |
| `deal_usart_digital_data()` | `void deal_usart_digital_data(void)` | 解析数字帧 → `IR_data_number[8]` |
| `deal_usart_analog_data()` | `void deal_usart_analog_data(void)` | 解析模拟帧 → `IR_data_analog[8]` |
| `send_ir_control_cmd()` | `void send_ir_control_cmd(calib, analog, digital)` | 下发配置命令 `$0,0,0#` 到传感器 |

**全局输出**：
- `uint8_t IR_data_number[8]` — 8 通道数字值 (0/1)
- `uint16_t IR_data_analog[8]` — 8 通道模拟值

#### 3. PID 循迹算法 ([app_irtracking.c/h](components/APP/IRTRACKING/))

**作用**：从 8 路红外传感器读取数字值，使用 PID 算法控制小车沿黑线行驶。

| 函数 | 签名 | 说明 |
|------|------|------|
| `line_walking()` | `void line_walking(void)` | 循迹主循环体，~100Hz 调用 |

**算法流程**：
```
1. 读取 IR_data_number[0..7]
2. 故障检测：
   - 全白 (0b00000000) → 丢线，停车
   - 全黑 (0b11111111) → 传感器故障，停车
3. 模式匹配（5 级优先级）：
   L1: 急弯模式（一侧全黑）
   L2: 双黑直行模式
   L3: 左偏修正
   L4: 右偏修正
   L5: 十字直行模式
   Fallback: 质心法计算偏差
4. PID 计算 → 转向输出
5. motion_car_control(speed, 0, steer)
```

**PID 参数**（编译时常量）：
```c
#define IRTRACK_KP  500   // 比例增益
#define IRTRACK_KI  2     // 积分增益
#define IRTRACK_KD  200   // 微分增益
```

**传感器反转**：如果传感器安装方向反向，设置 `#define IR_INVERT 1`。

#### 4. 红外遥控应用 ([app_ir_remote.c/h](components/APP/APP_IR_REMOTE/))

**作用**：接收 NEC 红外遥控命令，映射为小车运动。

| 函数 | 签名 | 说明 |
|------|------|------|
| `app_ir_remote_init()` | `void ...(void)` | 初始化 RMT 硬件 |
| `app_ir_remote_task(running)` | `void ...(bool running)` | 处理一帧遥控数据 |
| `app_ir_remote_get_ctx()` | `const ir_remote_ctx_t* ...(void)` | 获取遥控状态 |

**遥控按键映射**：

| 按键 | 功能 |
|------|------|
| UP (0x46) | 前进 |
| DOWN (0x15) | 后退 |
| LEFT (0x44) | 左转 |
| RIGHT (0x43) | 右转 |
| OK (0x40) | 停止 |
| 数字 1-9 | 速度预设 (150-550) |
| +/- | 速度微调 (±50) |

**可配置参数**：
```c
#define DEFAULT_SPEED     300   // 默认速度
#define TURN_DIFF         400   // 转弯差速
#define AUTO_STOP_MS      3000  // 3 秒无指令自动停车
#define REMOTE_INVERT_FB  0     // 前后反转修正
#define REMOTE_SWAP_LR    0     // 左右交换修正
```

#### 5. Jetson 视觉跟随 ([app_vision.c/h](components/APP/APP_VISION/))

**作用**：接收 Jetson Orin Nano 通过 UART2 发送的二进制运动帧，驱动小车。

| 函数 | 签名 | 说明 |
|------|------|------|
| `jetson_uart_task(arg)` | `void ...(void *arg)` | FreeRTOS 任务，50Hz 轮询 UART2 |

**帧协议**：
```
AA BB 05 04 [vx_H vx_L vz_H vz_L] CKSUM FF
│  │  │  │   └─── 4 字节数据 ────┘  │    │
│  │  │  │                         │    └── 帧尾
│  │  │  └── LEN=4                 └── 校验和 (CMD+LEN+DATA 累加取低8位)
│  │  └── CMD=0x05 (MOVE)
│  └── 帧头2=0xBB
└── 帧头1=0xAA
```

**安全机制**：
- 仅在 `MODE_VISION` 且 `g_car_running` 时驱动电机
- 超过 500ms 无帧 → 自动停车（`VISION_AUTOSTOP_MS`）
- 校验和不匹配 → 丢弃帧

**自测方法**（不接 Jetson，使用 PC 串口工具）：
```
发送: AA BB 05 04 01 2C 00 00 36 FF
解析: vx=300 (前进), vz=0 (不转)
校验: 0x05+0x04+0x01+0x2C+0x00+0x00 = 0x36 ✓
```

---

### main — 主入口

#### [main.c](main/main.c)

**作用**：固件入口，负责初始化、模式管理、任务创建。

**全局状态**（非 static，供 app_vision.c 引用）：
```c
volatile bool       g_car_running = false;       // 小车运行/停止
volatile car_mode_t g_mode        = MODE_LINE_TRACK;  // 当前模式
```

**操作模式枚举**：
```c
typedef enum {
    MODE_LINE_TRACK = 0,  // 循迹模式
    MODE_IR_REMOTE  = 1,  // 遥控模式
    MODE_VISION     = 2,  // 视觉跟随模式
} car_mode_t;
```

---

## 5. 通信协议

### 5.1 IR 传感器 UART 协议 (UART1)

| 方向 | 帧格式 | 说明 |
|------|--------|------|
| 接收 | `$D,1:0,2:1,...,8:0#` | 数字模式，8 通道 0/1 |
| 接收 | `$D,0,1,0,1,...#` | 数字模式（无前缀） |
| 接收 | `$A,1:val,...,8:val#` | 模拟模式，16 位值 |
| 发送 | `$0,0,0#` | 配置命令 (calib, analog, digital) |

### 5.2 Jetson 视觉协议 (UART2)

| 方向 | 帧格式 | 说明 |
|------|--------|------|
| 接收 | `AA BB 05 04 vx_H vx_L vz_H vz_L CK FF` | MOVE 命令 |
| vx | int16 大端, [-1000, 1000] | 前进/后退速度 |
| vz | int16 大端, [-2000, 2000] | 旋转速度 |

### 5.3 NEC 红外遥控协议 (RMT)

- 载波频率：38 kHz
- 协议：NEC (9ms 引导 + 4.5ms 间隔 + 32 位数据)
- 支持重复码（110ms 周期）

---

## 6. 任务架构

| 任务名 | 优先级 | 堆栈 | 周期/频率 | 职责 |
|--------|--------|------|-----------|------|
| `control` | **10 (最高)** | 4096 | ~1ms / 1kHz | 模式派发：循迹/遥控/视觉 |
| `ir_uart` | 9 | 3072 | ~10ms / 100Hz | IR 传感器数据接收 |
| `jetson_uart` | 9 | 3072 | 20ms / 50Hz | Jetson 视觉帧接收 |
| `key_task` | 5 | 2560 | 50ms / 20Hz | BOOT 按钮处理 |

**优先级设计理由**：
- `control_task` 优先级最高，保证循迹/遥控控制循环按时执行
- `ir_uart_task` 和 `jetson_uart_task` 同级，数据接收不被饿死
- `key_task` 优先级最低，按钮响应允许较慢

**调度关系**：
```
control_task (prio 10)
  │
  ├── MODE_LINE_TRACK → line_walking() [读 IR_data_number → PID → motion_car_control]
  ├── MODE_IR_REMOTE  → app_ir_remote_task() [读 NEC 帧 → control_speed]
  └── MODE_VISION     → bsp_ir_remote_drain() [电机由 jetson_uart_task 驱动]

ir_uart_task (prio 9)
  └── uart_read_bytes(UART1) → deal_ir_usart() → IR_data_number[8]

jetson_uart_task (prio 9)
  └── uart_read_bytes(UART2) → parse_byte() → motion_car_control()
```

---

## 7. 操作模式

### 7.1 按钮操作

| 操作 | 按钮 | 效果 |
|------|------|------|
| 启动/停止 | BOOT 短按 (< 2s) | 切换小车运行状态 |
| 切换模式 | BOOT 长按 (>= 2s) | 循环: 循迹 → 遥控 → 视觉 → 循迹 |

### 7.2 LED 指示

| 状态 | LED 行为 |
|------|----------|
| 循迹模式 + 停止 | 灭 |
| 循迹模式 + 运行 | 常亮 |
| 遥控模式 + 停止 | 慢闪 (~1Hz) |
| 遥控模式 + 运行 | 快闪 |
| 视觉模式 + 停止 | 灭 |
| 视觉模式 + 运行 | 常亮 |

### 7.3 模式切换时行为

- 切换模式时**自动停车**（`control_speed(0,0,0,0)`)
- LED 熄灭
- 串口日志打印新模式名称

---

## 8. 构建与烧录

### 前置条件

- ESP-IDF 5.4.4（安装在 `D:\Espressif\frameworks\esp-idf-v5.4.4`）
- ESP32-S3 工具链（xtensa-esp-elf-gcc）
- Windows：使用 ESP-IDF 命令提示符（PowerShell 或 CMD）

### 构建

```batch
cd /d d:\Temp\04_uart
idf.py build
```

### 烧录

```batch
idf.py -p COMx flash
```

### 监视串口输出

```batch
idf.py -p COMx monitor
```

### 编译选项

- 优化等级：`-O3`
- 浮点加速：`-ffast-math`
- 格式警告已抑制：`-Wno-error=format`
- **已排除 `esp_lcd` 组件**（避免 GCC 内部编译器错误）

---

## 9. 使用说明

### 9.1 首次上电流程

1. 连接硬件（电机驱动 I2C、IR 传感器 UART1、红外接收头 GPIO2）
2. 上电 → 小车默认进入**循迹模式**、**停止状态**
3. 短按 BOOT → 启动循迹
4. 长按 BOOT → 切换到遥控模式 → 用红外遥控器操作
5. 再长按 → 切换到视觉模式 → 连接 Jetson

### 9.2 循迹模式使用

1. 将小车放在黑线上
2. IR 传感器阵列应覆盖黑线
3. 短按 BOOT 启动
4. 小车自动沿黑线行驶
5. 再按 BOOT 停止

### 9.3 遥控模式使用

1. 长按 BOOT 切换到遥控模式（LED 慢闪）
2. 短按 BOOT 启动
3. 使用正点原子红外遥控器控制方向
4. 数字键 1-9 调整速度
5. 3 秒无操作自动停车

### 9.4 视觉模式使用

1. 长按 BOOT 切换到视觉模式
2. 连接 Jetson → ESP32 UART2（TX→GPIO18, RX→GPIO17, GND 共地）
3. Jetson 按协议发送 `AA BB 05 04 ...` 帧
4. 小车接收并执行运动指令
5. Jetson 停止发送 → 500ms 后小车自动停车

---

## 10. 扩展与调试

### 10.1 添加新的电机类型

在 [app_motor.c](components/APP/APP_MOTOR/app_motor.c) 的 `set_motor_config()` 中新增 `else if` 分支：

```c
} else if (motor_type == 6) {
    set_motor_type(...);
    set_pluse_phase(...);
    set_pluse_line(...);
    set_wheel_dis(...);
    set_motor_deadzone(...);
}
```

然后在 [bsp_config.h](components/CF/CONFIGURE/bsp_config.h) 中设置 `MOTOR_TYPE 6`。

### 10.2 调试日志标签

所有日志使用 `TAG "LINE_TRACK"`，可通过以下命令过滤：

```bash
idf.py monitor | grep LINE_TRACK
```

### 10.3 常见故障排查

| 现象 | 可能原因 | 检查方法 |
|------|----------|----------|
| IR 传感器无数据 | 接线错误/波特率不匹配 | 串口日志 "NO UART DATA for 5 seconds" |
| 电机不转 | I2C 未连接/电机类型错误 | 检查 `MOTOR_TYPE` 与硬件是否匹配 |
| 循迹跑偏 | PID 参数不适配/传感器反转 | 调整 `IRTRACK_KP/KI/KD` 或设置 `IR_INVERT` |
| 遥控无响应 | RMT 引脚错误/遥控器不匹配 | 检查 `IR_REMOTE_GPIO` 和遥控器型号 |
| Jetson 无通信 | UART2 接线错误/引脚冲突 | 确认 GPIO17/18 未被其他功能占用 |
| GCC 编译崩溃 | `esp_lcd` 组件触发 ICE | 已在顶层 CMakeLists 排除，检查是否被恢复 |

### 10.4 性能调优

- **循迹 PID**：先调整 `IRTRACK_KP`（比例），再加 `IRTRACK_KD`（微分阻尼），最后调 `IRTRACK_KI`（积分消除稳态误差）
- **遥控响应**：减小 `AUTO_STOP_MS` 可加快停止响应，增大可避免误停车
- **视觉延迟**：减小 `VISION_AUTOSTOP_MS` 可更快停车，但可能因 Jetson 帧间隔波动误触发

---

> 📖 配套文档：[1.设计文档.md](1.设计文档.md) | [2.Jetson端仅接摄像头实施方案.md](2.Jetson端仅接摄像头实施方案.md) | [esp32_vision_follow.md](esp32_vision_follow.md)

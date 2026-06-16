# ESP32-S3 智能小车固件说明

## 作用简介

本项目是一个基于 ESP32-S3 的智能小车固件，支持两种运行模式：

- `LINE_TRACK`（巡线模式）：通过 8 通道红外循迹传感器读取线路数据，使用 PID 算法自动跟随黑线行驶。
- `IR_REMOTE`（红外遥控模式）：通过 NEC 协议红外遥控器控制小车前进、后退、左转、右转、减速/加速和停止。

该固件适配 Alientek DNESP32S3 开发板，并且使用 I2C 驱动电机控制板、UART 接收循迹传感器数据、RMT 接收红外遥控信号。

## 主要功能

- 8 通道 IR 巡线传感器数据解析
- PID 算法闭环控制小车方向
- NEC 红外遥控控制逻辑
- BOOT 按键短按启动/停止小车
- BOOT 按键长按切换巡线/红外遥控模式
- LED 状态指示不同运行状态
- 丢线、全黑、红外信号丢失保护机制

## 硬件接口

- `I2C_SCL_GPIO = GPIO_NUM_4`
- `I2C_SDA_GPIO = GPIO_NUM_5`
- `IR_UART_TX = GPIO_NUM_35`
- `IR_UART_RX = GPIO_NUM_36`
- `IR_REMOTE_GPIO = GPIO_NUM_2`
- `LED_GPIO_PIN = GPIO_NUM_1`
- `BOOT_GPIO_PIN = GPIO_NUM_0`

## 代码结构

- `main/main.c`
  - 程序入口 `app_main()`
  - 启动三个 FreeRTOS 任务：`ir_uart_task`、`control_task`、`key_task`
  - 初始化 LED、按键、I2C 电机、UART IR 传感器、红外遥控模块
  - 设置电机配置并发送 IR 传感器数字模式命令

- `components/APP/IRTRACKING/app_irtracking.c`
  - `line_walking()`：从 `IR_data_number[0..7]` 读取 8 路数字巡线数据
  - 通过模式匹配 + 中心质点计算线路偏差
  - PID 计算输出，并调用 `motion_car_control()` 控制小车

- `components/APP/APP_IR_REMOTE/app_ir_remote.c`
  - `app_ir_remote_init()`：初始化红外遥控接收模块
  - `app_ir_remote_task(bool running)`：解析 NEC 按键，并转成车控命令
  - 支持速度调节、预设、自动停机保护

- `components/APP/APP_USART/app_usart.c`
  - `deal_ir_usart()`：接收 UART 数据帧 `$...#`
  - `deal_usart_digital_data()`：解析数字巡线数据并写入 `IR_data_number`
  - `send_ir_control_cmd()`：向 IR 传感器发送命令，启用数字/模拟模式

- `components/BSP/BSP_UART/bsp_uart.c`
  - `bsp_uart_ir_init()`：初始化 UART1，115200 波特，RX=GPIO36
  - `bsp_uart_ir_send()`：发送 UART 命令

- `components/BSP/BSP_IR_REMOTE/bsp_ir_remote.c`
  - 使用 RMT 接收 NEC 波形
  - `bsp_ir_remote_receive()` 解析遥控地址/命令并处理重复码
  - `bsp_ir_remote_drain()`：在巡线模式下定时清空 RMT 缓冲

- `components/BSP/BSP_MOTOR/bsp_motor_iic.c`
  - I2C 控制电机驱动模块，`control_speed()` 输出 4 路电机速度

## 运行逻辑详解

### 1. 启动流程

- `app_main()` 初始化 NVS、LED、按键、I2C、UART、红外遥控
- 调用 `set_motor_config(MOTOR_TYPE)` 根据电机类型配置驱动参数
- 发送 `send_ir_control_cmd(0,0,1)` 开启 IR 传感器数字模式
- 创建任务：
  - `ir_uart_task`：持续读取 UART 数据并交给 `deal_ir_usart()` 解析
  - `control_task`：根据当前模式和运行状态调度：
    - 巡线模式：`line_walking()`
    - 红外模式：`app_ir_remote_task(g_car_running)`
  - `key_task`：检测 BOOT 按键，短按切换启停，长按切换模式

### 2. BOOT 按键行为

- 短按（< 2 秒）
  - 切换 `g_car_running` 状态
  - 运行时变为 LED 常亮
  - 停止时调用 `control_speed(0, 0, 0, 0)` 停车

- 长按（>= 2 秒）
  - 进入模式切换
  - 将小车停止，LED 熄灭
  - 切换 `MODE_LINE_TRACK <-> MODE_IR_REMOTE`
  - 日志打印当前模式

### 3. 巡线模式

- `ir_uart_task` 从 UART 读取 IR 传感器数据帧
- `deal_ir_usart()` 解析出 `IR_data_number[0..7]`
- `control_task` 在 `line_walking()` 中：
  - 先检查是否全部白、全部黑
  - 匹配特定传感器组合判断紧急弯、交叉路口
  - 计算偏差 `err`
  - 通过 PID 生成转向值
  - 调用 `motion_car_control(LINE_SPEED,0,steer)` 控制电机

### 4. 红外遥控模式

- `app_ir_remote_task()` 读取 `bsp_ir_remote_receive()` 的 NEC 命令
- 常用按钮映射如下：
  - UP/DOWN -> 前进/后退
  - LEFT/RIGHT -> 左转/右转
  - OK/POWER -> 停止
  - VOL+/VOL- -> 调速
  - 0~9 -> 速度预设
- 如无信号 3 秒，自动停止以保障安全

## LED 指示说明

- LED 关闭：小车停止或巡线模式停止
- LED 常亮：小车运行中
- 红外模式停止：慢闪
- 红外模式运行：快速闪烁（虽然代码中未专门设置 fast blink，但运行时 LED 常亮）

## 如何编译和运行

### 先决条件

- 已安装 ESP-IDF
- 已配置 ESP-IDF 环境变量
- 目标平台为 ESP32-S3
- 连接电源和开发板

### 编译

在项目根目录执行：

```bash
idf.py build
```

或使用 VS Code 中的任务：

- `Build - Build project`

### 烧写

```bash
idf.py flash -p <串口端口> -b <波特率>
```

如果使用 VS Code 任务，可运行：

- `Flash - Flash the device`

### 监控串口输出

```bash
idf.py -p <串口端口> monitor
```

或使用 VS Code 任务：

- `Monitor: Start the monitor`

### 注意

- 串口端口参数通常为 `COMx`（Windows）
- 波特率可根据 `sdkconfig` 中设置的上传速率调整
- 如果需要清除构建结果，可运行 `idf.py fullclean`

## 重要文件

- `main/main.c`：程序入口与任务调度
- `components/APP/IRTRACKING/app_irtracking.c`：巡线控制算法
- `components/APP/APP_IR_REMOTE/app_ir_remote.c`：红外遥控处理
- `components/APP/APP_USART/app_usart.c`：UART 数据解析
- `components/BSP/BSP_UART/bsp_uart.c`：UART 初始化与发送
- `components/BSP/BSP_IR_REMOTE/bsp_ir_remote.c`：NEC 红外接收
- `components/CF/CONFIGURE/bsp_config.h`：引脚与电机类型配置

## 运行方式总结

1. 上电并连接开发板。
2. 在默认模式下：短按 BOOT 开始巡线或停止，长按 BOOT 切换到红外遥控模式。
3. 红外遥控模式下使用遥控器进行前进/后退/转向/加速/减速。
4. 如需重新编译，使用 `idf.py build`。
5. 烧写固件后使用 `idf.py monitor` 查看日志输出。

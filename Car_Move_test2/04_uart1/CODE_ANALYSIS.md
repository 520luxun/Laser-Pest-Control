# 04_uart 项目分析文档

## 一、项目整体作用

本项目是一个基于 ESP32-S3 的 8 通道红外循迹小车控制程序。它通过 UART 接收红外传感器模块的数据，通过 I2C 控制 4 路电机驱动模块，并使用按键控制启动/停止。

项目主要功能：
- 读取外部红外传感器模块的串口数据
- 解析数字循迹传感器输出，并生成 8 路传感器状态
- 使用 PID 算法与优先判决逻辑执行巡线控制
- 通过 I2C 向电机驱动模块发送速度指令
- 通过 BOOT 按键切换运行/停止状态
- 使用 LED 指示当前运行状态

## 二、关键代码文件与模块

### 1. `main/main.c`
- 程序入口：`app_main()`
- 初始化 NVS、LED、按键、I2C、UART
- 设置电机参数：`set_motor_config(MOTOR_TYPE)`
- 设置红外模块为数字模式：`send_ir_control_cmd(0, 0, 1)`
- 创建三个 FreeRTOS 任务：
  - `ir_uart_task`：读取 IR UART 数据并解析
  - `control_task`：执行循迹控制逻辑
  - `key_task`：读取 BOOT 按键，控制启停
- 运行提示：按 BOOT 按键启停小车

### 2. `components/APP/APP_USART/app_usart.c`
- `deal_ir_usart(uint8_t rx_byte)`：解析 UART 数据帧，支持以 `$` 开始、`#` 结束的完整帧。
- `deal_usart_digital_data()`：解析数字数据格式；支持两种格式：
  - `$D,x1:0,x2:1,...x8:0#`
  - `$D,1:0,2:1,...8:0#`
- `send_ir_control_cmd(uint8_t calibrate, uint8_t analog_en, uint8_t digital_en)`：构造控制命令发送给 IR 模块，启用/禁用模拟和数字模式。
- 全局变量：`IR_data_number[8]` 用于存放 8 路数字传感器状态。

### 3. `components/APP/IRTRACKING/app_irtracking.c`
- `line_walking()`：巡线核心控制函数。
- 读取 `IR_data_number[0..7]` 后进行：
  - 传感器信号反转支持（`IR_INVERT`）
  - 丢线检测：全部白色停止，全部黑色慢速直行
  - 优先判决规则：根据传感器组合判断急转弯、直行、偏左、偏右、十字路口
  - 回退策略：未匹配规则时，用中心重心法计算误差
  - PID 计算：`pid_ir_calc()` 生成舵机转向输出
  - 速度下发：`motion_car_control(IRR_SPEED, 0, pid_output_irr)`

### 4. `components/APP/APP_MOTOR/app_motor.c`
- `set_motor_config(int motor_type)`：根据不同底盘类型写入电机驱动模块配置寄存器。
- `motion_car_control(int16_t v_x, int16_t v_y, int16_t v_z)`：将前进/后退速度和转向量转成 4 路电机速度，并调用 `control_speed()`。
- 速度范围限制在 `-1000` 到 `1000`。

### 5. `components/BSP/BSP_MOTOR/bsp_motor_iic.c`
- `motor_iic_init()`：初始化 I2C 总线。
- `control_speed(int16_t m1, int16_t m2, int16_t m3, int16_t m4)`：向电机驱动寄存器写 4 个速度值。
- 其他函数用于写入电机参数：类型、死区、脉冲线数、相位、轮径等。
- I2C 设备地址：`0x26`。

### 6. `components/BSP/BSP_UART/bsp_uart.c`
- `bsp_uart_ir_init()`：初始化 UART1，用于 IR 传感器数据接收。
- `bsp_uart_ir_send()`：发送串口命令给 IR 模块。

### 7. `components/BSP/KEY/key.c`
- `key_init()`：配置 BOOT 按键为输入上拉。
- `key_scan(uint8_t mode)`：检测按键按下，支持防抖。

### 8. `components/BSP/LED/led.c`
- `led_init()`：初始化 LED 引脚并默认关闭。
- `LED(x)` 宏定义在 `led.h` 中，用于控制 LED 灯。

## 三、硬件接口与端口配置

### 1. I2C 电机驱动
- SCL：`GPIO_NUM_4`
- SDA：`GPIO_NUM_5`
- I2C 总线：`I2C_NUM_0`
- 电机驱动地址：`0x26`

### 2. IR 传感器 UART
- UART 端口：`UART_NUM_1`
- TX：`GPIO_NUM_35`
- RX：`GPIO_NUM_36`
- 波特率：`115200`

### 3. 其他
- BOOT 按键：`GPIO_NUM_0`
- LED 指示灯：`GPIO_NUM_1`

### 4. 电机底盘类型
- `components/CF/CONFIGURE/bsp_config.h` 中：`#define MOTOR_TYPE 2`
- 类型说明：
  - `1`: 520
  - `2`: 310
  - `3`: encoder_TT
  - `4`: TT_reduction
  - `5`: L-type_520

## 四、运行机制

### 1. 任务结构
- `ir_uart_task`：主 UART 数据读取任务。
  - 一次最多读取 64 字节
  - 每次空闲 10 ms
  - 当连续读取约 1000 字节后 `vTaskDelay(1)`，让 IDLE 任务和看门狗运行
- `control_task`：循迹控制循环。
  - 先延时 500 ms
  - 当 `g_car_running == true` 时，持续执行 `line_walking()`
  - 每次循环 `vTaskDelay(1)`，对应约 10 ms
- `key_task`：按键扫描与启停。
  - 检测 BOOT 按键按下
  - 切换 `g_car_running`
  - 运行时 LED 开，停止时 LED 关，并归零电机速度

### 2. 启动流程
1. 程序上电启动。
2. `app_main()` 调用 `nvs_flash_init()` 初始化 NVS。
3. 初始化 LED 和按键。
4. 初始化 I2C、电机参数、UART。
5. 发送 IR 模块控制命令，进入数字模式。
6. 启动三个任务。
7. 程序进入待机，等待 BOOT 按键启动车辆。

## 五、如何编译与运行

### 1. 使用 ESP-IDF 命令行
1. 打开 ESP-IDF 开发环境终端。
2. 进入项目目录：
```bash
cd "d:/keil5code/Code/Long-term Code/Car_Move_test3/04_uart"
```
3. 构建项目：
```bash
idf.py build
```
4. 烧录固件：
```bash
idf.py -p <your-port> flash
```
5. 监视串口输出：
```bash
idf.py -p <your-port> monitor
```

### 2. 使用 VS Code 工作区任务
项目中已有任务：
- `Build - Build project`
- `Flash - Flash the device`
- `Monitor: Start the monitor`

可直接在 VS Code `运行任务` 中执行。

### 3. 运行后操作
- 烧录完成后，重启设备。
- 观察串口日志，确认程序启动完成。
- 按 BOOT 按键启动/停止小车。
- 运行时 LED 灯亮。

## 六、注意事项

- 请输入正确的串口端口号，否则无法烧录与监视。
- 硬件必须按 `bsp_config.h` 中定义的引脚接线：IR 传感器 TX->GPIO36、RX->GPIO35，I2C SCL->GPIO4、SDA->GPIO5。
- 如果 IR 模块输出的逻辑与预期相反，可修改 `app_irtracking.c` 中 `IR_INVERT` 值。
- 若出现 `NO UART DATA for 5 seconds`，说明 IR 串口没有数据或接线错误。
- `MOTOR_TYPE` 可根据底盘类型调整，以匹配电机驱动模块配置。

## 七、重要函数关系图

- `app_main()`
  - `led_init()` / `LED(1)`
  - `key_init()`
  - `motor_iic_init()`
  - `bsp_uart_ir_init()`
  - `set_motor_config(MOTOR_TYPE)`
  - `send_ir_control_cmd(0, 0, 1)`
  - `xTaskCreate(ir_uart_task)`
  - `xTaskCreate(control_task)`
  - `xTaskCreate(key_task)`

- `ir_uart_task()`
  - `uart_read_bytes()`
  - `deal_ir_usart()`
    - `deal_usart_digital_data()`
      - 更新 `IR_data_number`

- `control_task()`
  - `line_walking()`
    - `pid_ir_calc()`
    - `motion_car_control()`
      - `control_speed()`

- `key_task()`
  - `key_scan()`
  - `LED()`
  - `control_speed(0,0,0,0)`

## 八、结论

这个项目实现了一个基于 ESP32-S3 的红外循迹小车控制应用，核心是将外部 IR 传感器数据转为数字状态，通过 PID 和优先逻辑驱动电机完成巡线。项目已经包含完整的任务框架、硬件接口和运行流程，适合在支持 ESP-IDF 的开发环境中编译烧录。

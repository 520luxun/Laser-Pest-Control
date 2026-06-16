# ESP32-S3（04_uart）视觉跟随接入 — 路线A 交付件

> 配套 Jetson 侧改动（本仓库 `jetson_app/`）。04_uart 是独立 ESP-IDF 工程，
> 把下面代码加进去即可让小车接收 Jetson 的运动指令。STM32 云台/激光逻辑不涉及。

## 0. 总览

Jetson 经**第二路 UART**给小车发二进制帧，小车解析后调用现有 `motion_car_ctrl(vx, vz)`。

```
Jetson  ──(GPIO UART, 115200, 8N1)──▶  ESP32-S3 UART2(GPIO18 RX)
帧: AA BB 05 04 [vx_H vx_L vz_H vz_L] CK FF      CK=(CMD+LEN+sum(DATA))&0xFF
    vx ∈ [-1000,1000] 前后 ;  vz ∈ [-2000,2000] 旋转（与 motion_car_ctrl 同量纲）
```

> 注意接线：Jetson 的 **TX → ESP32 的 RX(GPIO18)**，**RX ← ESP32 的 TX(GPIO17)**，**共地 GND**。
> Jetson UART 为 3.3V，与 ESP32-S3 电平一致，可直连。

## 1. bsp_config.h — 新增宏

```c
/* ---- Jetson UART (vision follow) ---- */
#define JETSON_UART_PORT     UART_NUM_2
#define JETSON_UART_TX       GPIO_NUM_17
#define JETSON_UART_RX       GPIO_NUM_18
#define JETSON_UART_BAUD     115200
#define VISION_AUTOSTOP_MS   500     /* 超过此时间无帧 → 自动停车 */
```

## 2. 第二路 UART 初始化（bsp_uart.c 追加）

```c
#include "driver/uart.h"
#include "bsp_config.h"

void bsp_jetson_uart_init(void)
{
    const uart_config_t cfg = {
        .baud_rate = JETSON_UART_BAUD,
        .data_bits = UART_DATA_8_BITS,
        .parity    = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    uart_driver_install(JETSON_UART_PORT, 256, 0, 0, NULL, 0);
    uart_param_config(JETSON_UART_PORT, &cfg);
    uart_set_pin(JETSON_UART_PORT, JETSON_UART_TX, JETSON_UART_RX,
                 UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
}
```

## 3. 帧解析 + 任务（新文件 app_vision.c，移植自 STM32 uart_cmd.c 状态机）

```c
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/uart.h"
#include "esp_timer.h"
#include "bsp_config.h"
#include "app_motor.h"      /* motion_car_ctrl(vx, vz) */

#define MAX_DATA_LEN 16
typedef struct { uint8_t cmd, len, data[MAX_DATA_LEN]; } UartFrame;

/* 逐字节状态机：AA BB CMD LEN DATA... CHECKSUM FF（与 STM32 端完全一致） */
typedef enum { S_HEAD1, S_HEAD2, S_CMD, S_LEN, S_DATA, S_CHKSUM, S_TAIL } ParseState;

static int parse_byte(uint8_t b, UartFrame *out)
{
    static ParseState state = S_HEAD1;
    static UartFrame  pend;
    static uint8_t    idx = 0, chk = 0;

    switch (state) {
    case S_HEAD1: if (b == 0xAA) state = S_HEAD2; break;
    case S_HEAD2: state = (b == 0xBB) ? S_CMD : S_HEAD1; break;
    case S_CMD:   pend.cmd = b; chk = b; state = S_LEN; break;
    case S_LEN:   pend.len = b; chk += b; idx = 0;
                  state = (b == 0) ? S_CHKSUM : S_DATA; break;
    case S_DATA:  if (idx < MAX_DATA_LEN) pend.data[idx] = b;
                  chk += b; if (++idx >= pend.len) state = S_CHKSUM; break;
    case S_CHKSUM: state = ((chk & 0xFF) == b) ? S_TAIL : S_HEAD1; break;
    case S_TAIL:  state = S_HEAD1;
                  if (b == 0xFF) { *out = pend; return 1; } break;
    }
    return 0;
}

void jetson_uart_task(void *arg)
{
    uint8_t buf[64];
    UartFrame f;
    int64_t last_rx_us = esp_timer_get_time();

    while (1) {
        int n = uart_read_bytes(JETSON_UART_PORT, buf, sizeof(buf),
                                pdMS_TO_TICKS(20));
        for (int i = 0; i < n; i++) {
            if (parse_byte(buf[i], &f) && f.cmd == 0x05 && f.len == 4) {
                int16_t vx = (int16_t)((f.data[0] << 8) | f.data[1]);  /* 大端 */
                int16_t vz = (int16_t)((f.data[2] << 8) | f.data[3]);
                motion_car_ctrl(vx, vz);          /* 复用现有差速运动 */
                last_rx_us = esp_timer_get_time();
            }
        }
        /* 通信超时保护：长时间无帧立即停车 */
        if ((esp_timer_get_time() - last_rx_us) > VISION_AUTOSTOP_MS * 1000) {
            motion_car_ctrl(0, 0);
            last_rx_us = esp_timer_get_time();    /* 避免反复刷停车日志 */
        }
    }
}
```

## 4. main.c 接入

```c
bsp_jetson_uart_init();
xTaskCreate(jetson_uart_task, "jetson_uart", 3072, NULL, 9, NULL);
```

- 建议把它做成 BOOT 长按可切换的**第三种模式 `MODE_VISION`**（循迹→遥控→视觉）。
  进入 `MODE_VISION` 时由本任务驱动；其它模式下让本任务跳过 `motion_car_ctrl`
  （加一个全局 `g_mode == MODE_VISION` 判断即可），避免和循迹/遥控抢电机。
- 优先级 9，与 `ir_uart_task` 同级、低于 `control_task`(10)，不影响既有调度。

## 5. 自测（不接 Jetson）

PC 串口工具按协议手发一帧（前进 vx=300=0x012C, 不转 vz=0）：
```
AA BB 05 04 01 2C 00 00 36 FF
CK = (0x05+0x04+0x01+0x2C+0x00+0x00) & 0xFF = 0x36
```
> 校验和务必现算：`CK=(0x05+0x04+vx_H+vx_L+vz_H+vz_L)&0xFF`。
> 发完停发 ≥500ms，观察小车自动停车（验证 `VISION_AUTOSTOP_MS`）。

## 6. 方向校准

若 Jetson 让「左转」而小车右转，或前进变后退：优先用 04_uart 既有的
`INV_M1..INV_M4` 宏或 `motion_car_ctrl` 内差速符号调整（见 04_uart 文档 §12.3），
**不要**改 Jetson 端符号，保持上位机语义干净。

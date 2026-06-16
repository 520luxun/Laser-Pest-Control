#include "bsp_uart.h"

void bsp_uart_ir_init(void)
{
    uart_config_t cfg = {
        .baud_rate  = IR_UART_BAUDRATE,
        .data_bits  = UART_DATA_8_BITS,
        .parity     = UART_PARITY_DISABLE,
        .stop_bits  = UART_STOP_BITS_1,
        .flow_ctrl  = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };

    uart_driver_install(IR_UART_PORT, 1024, 0, 0, NULL, 0);
    uart_param_config(IR_UART_PORT, &cfg);
    uart_set_pin(IR_UART_PORT, IR_UART_TX, IR_UART_RX,
                 UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);

    ESP_LOGI(TAG, "UART%d (IR sensor) init: TX=GPIO%d RX=GPIO%d baud=%d",
             IR_UART_PORT, IR_UART_TX, IR_UART_RX, IR_UART_BAUDRATE);
}

void bsp_uart_ir_send(const uint8_t *data, size_t len)
{
    uart_write_bytes(IR_UART_PORT, data, len);
}

int bsp_uart_ir_read_byte(uint8_t *byte, int timeout_ms)
{
    return uart_read_bytes(IR_UART_PORT, byte, 1, pdMS_TO_TICKS(timeout_ms));
}

void bsp_jetson_uart_init(void)
{
    uart_config_t cfg = {
        .baud_rate  = JETSON_UART_BAUD,
        .data_bits  = UART_DATA_8_BITS,
        .parity     = UART_PARITY_DISABLE,
        .stop_bits  = UART_STOP_BITS_1,
        .flow_ctrl  = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };

    uart_driver_install(JETSON_UART_PORT, 256, 0, 0, NULL, 0);
    uart_param_config(JETSON_UART_PORT, &cfg);
    uart_set_pin(JETSON_UART_PORT, JETSON_UART_TX, JETSON_UART_RX,
                 UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);

    ESP_LOGI(TAG, "UART%d (Jetson vision) init: TX=GPIO%d RX=GPIO%d baud=%d",
             JETSON_UART_PORT, JETSON_UART_TX, JETSON_UART_RX, JETSON_UART_BAUD);
}

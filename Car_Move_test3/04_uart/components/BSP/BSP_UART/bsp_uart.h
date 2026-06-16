#ifndef BSP_UART_H
#define BSP_UART_H

#include "bsp_config.h"

void bsp_uart_ir_init(void);
void bsp_uart_ir_send(const uint8_t *data, size_t len);
int  bsp_uart_ir_read_byte(uint8_t *byte, int timeout_ms);

void bsp_jetson_uart_init(void);

#endif /* BSP_UART_H */

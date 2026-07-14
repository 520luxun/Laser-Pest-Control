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

/* USART1 RX ring buffer — for ESP32 $S feedback */
extern volatile uint8_t  uart1_rx_buf[UART_RX_BUF_SIZE];
extern volatile uint16_t uart1_rx_head;
extern volatile uint16_t uart1_rx_tail;
extern volatile uint8_t  uart1_rx_complete;

uint8_t uart1_rx_available(void);
uint8_t uart1_read_byte(void);
void    uart1_reset_rx(void);

#endif

#ifndef APP_USART_H
#define APP_USART_H

#include "bsp_config.h"
#include <stdlib.h>

#define IR_NUM 8

extern uint8_t  IR_data_number[IR_NUM];
extern uint16_t IR_data_analog[IR_NUM];
extern uint8_t  g_analog_mode;
extern uint8_t  g_digital_mode;

void deal_ir_usart(uint8_t rx_byte);
void deal_usart_digital_data(void);
void deal_usart_analog_data(void);
void send_ir_control_cmd(uint8_t calibrate, uint8_t analog_en, uint8_t digital_en);

#endif /* APP_USART_H */

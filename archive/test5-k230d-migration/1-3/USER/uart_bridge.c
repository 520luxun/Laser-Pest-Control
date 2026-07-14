#include "uart_bridge.h"

volatile uint8_t  uart2_rx_buf[UART_RX_BUF_SIZE];
volatile uint16_t uart2_rx_head = 0;
volatile uint16_t uart2_rx_tail = 0;
volatile uint8_t  uart2_rx_complete = 0;

volatile uint8_t  uart1_rx_buf[UART_RX_BUF_SIZE];
volatile uint16_t uart1_rx_head = 0;
volatile uint16_t uart1_rx_tail = 0;
volatile uint8_t  uart1_rx_complete = 0;

/* ---- USART1 (↔ ESP32) ---- */
void uart1_init(uint32_t baud)
{
    GPIO_InitTypeDef  gpio;
    USART_InitTypeDef usart;
    NVIC_InitTypeDef  nvic;

    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOA, ENABLE);
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_USART1, ENABLE);

    GPIO_PinAFConfig(GPIOA, GPIO_PinSource9, GPIO_AF_USART1);
    GPIO_PinAFConfig(GPIOA, GPIO_PinSource10, GPIO_AF_USART1);

    gpio.GPIO_Pin   = UART1_TX_PIN | UART1_RX_PIN;
    gpio.GPIO_Mode  = GPIO_Mode_AF;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    gpio.GPIO_OType = GPIO_OType_PP;
    gpio.GPIO_PuPd  = GPIO_PuPd_UP;
    GPIO_Init(GPIOA, &gpio);

    usart.USART_BaudRate            = baud;
    usart.USART_WordLength          = USART_WordLength_8b;
    usart.USART_StopBits            = USART_StopBits_1;
    usart.USART_Parity              = USART_Parity_No;
    usart.USART_HardwareFlowControl  = USART_HardwareFlowControl_None;
    usart.USART_Mode                = USART_Mode_Tx | USART_Mode_Rx;  /* TX+RX ↔ ESP32 */
    USART_Init(USART1, &usart);

    /* RX interrupt for ESP32 feedback ($S frames) */
    USART_ITConfig(USART1, USART_IT_RXNE, ENABLE);
    nvic.NVIC_IRQChannel                   = USART1_IRQn;
    nvic.NVIC_IRQChannelPreemptionPriority  = 1;
    nvic.NVIC_IRQChannelSubPriority         = 1;
    nvic.NVIC_IRQChannelCmd                = ENABLE;
    NVIC_Init(&nvic);

    USART_Cmd(USART1, ENABLE);
}

void uart1_send_byte(uint8_t data)
{
    while (USART_GetFlagStatus(USART1, USART_FLAG_TXE) == RESET);
    USART_SendData(USART1, data);
}

void uart1_send_bytes(const uint8_t *data, uint16_t len)
{
    for (uint16_t i = 0; i < len; i++) {
        uart1_send_byte(data[i]);
    }
}

void uart1_send_string(const char *str)
{
    while (*str) uart1_send_byte((uint8_t)*str++);
}

/* ---- USART2 (← PC/K230D YOLO data) ---- */
void uart2_init(uint32_t baud)
{
    GPIO_InitTypeDef  gpio;
    USART_InitTypeDef usart;
    NVIC_InitTypeDef  nvic;

    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOA, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_USART2, ENABLE);

    GPIO_PinAFConfig(GPIOA, GPIO_PinSource2, GPIO_AF_USART2);
    GPIO_PinAFConfig(GPIOA, GPIO_PinSource3, GPIO_AF_USART2);

    gpio.GPIO_Pin   = UART2_TX_PIN | UART2_RX_PIN;
    gpio.GPIO_Mode  = GPIO_Mode_AF;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    gpio.GPIO_OType = GPIO_OType_PP;
    gpio.GPIO_PuPd  = GPIO_PuPd_UP;
    GPIO_Init(GPIOA, &gpio);

    usart.USART_BaudRate            = baud;
    usart.USART_WordLength          = USART_WordLength_8b;
    usart.USART_StopBits            = USART_StopBits_1;
    usart.USART_Parity              = USART_Parity_No;
    usart.USART_HardwareFlowControl  = USART_HardwareFlowControl_None;
    usart.USART_Mode                = USART_Mode_Tx | USART_Mode_Rx;
    USART_Init(USART2, &usart);

    /* RX interrupt */
    USART_ITConfig(USART2, USART_IT_RXNE, ENABLE);
    nvic.NVIC_IRQChannel                   = USART2_IRQn;
    nvic.NVIC_IRQChannelPreemptionPriority  = 1;
    nvic.NVIC_IRQChannelSubPriority         = 0;
    nvic.NVIC_IRQChannelCmd                = ENABLE;
    NVIC_Init(&nvic);

    USART_Cmd(USART2, ENABLE);
}

void uart2_send_byte(uint8_t data)
{
    while (USART_GetFlagStatus(USART2, USART_FLAG_TXE) == RESET);
    USART_SendData(USART2, data);
}

void uart2_send_string(const char *str)
{
    while (*str) uart2_send_byte((uint8_t)*str++);
}

/* ---- Ring buffer for main loop ---- */
uint8_t uart2_rx_available(void)
{
    return (uart2_rx_head != uart2_rx_tail);
}

uint8_t uart2_read_byte(void)
{
    uint8_t data = uart2_rx_buf[uart2_rx_tail];
    uart2_rx_tail = (uart2_rx_tail + 1) % UART_RX_BUF_SIZE;
    return data;
}

void uart2_reset_rx(void)
{
    uart2_rx_head = 0;
    uart2_rx_tail = 0;
    uart2_rx_complete = 0;
}

/* ---- USART1 RX ring buffer (ESP32 $S feedback) ---- */
uint8_t uart1_rx_available(void)
{
    return (uart1_rx_head != uart1_rx_tail);
}

uint8_t uart1_read_byte(void)
{
    uint8_t data = uart1_rx_buf[uart1_rx_tail];
    uart1_rx_tail = (uart1_rx_tail + 1) % UART_RX_BUF_SIZE;
    return data;
}

void uart1_reset_rx(void)
{
    uart1_rx_head = 0;
    uart1_rx_tail = 0;
    uart1_rx_complete = 0;
}

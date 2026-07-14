#include "ov5640.h"
#include <string.h>

/* ---- SCCB soft I2C ---- */
#define SCCB_SCL_SET()   GPIO_SetBits(GPIOD, GPIO_Pin_6)
#define SCCB_SCL_CLR()   GPIO_ResetBits(GPIOD, GPIO_Pin_6)
#define SCCB_SDA_SET()   GPIO_SetBits(GPIOD, GPIO_Pin_7)
#define SCCB_SDA_CLR()   GPIO_ResetBits(GPIOD, GPIO_Pin_7)
#define SCCB_SDA_READ()  GPIO_ReadInputDataBit(GPIOD, GPIO_Pin_7)

static void sccb_delay(void) {
    for (volatile int i = 0; i < 200; i++) __NOP();  /* was 50, relaxed for stability */
}

static void sccb_start(void) {
    SCCB_SDA_SET(); sccb_delay();
    SCCB_SCL_SET(); sccb_delay();
    SCCB_SDA_CLR(); sccb_delay();
    SCCB_SCL_CLR(); sccb_delay();
}

static void sccb_stop(void) {
    SCCB_SDA_CLR(); sccb_delay();
    SCCB_SCL_SET(); sccb_delay();
    SCCB_SDA_SET(); sccb_delay();
}

static uint8_t sccb_write_byte(uint8_t data) {
    for (int i = 7; i >= 0; i--) {
        if (data & (1 << i)) SCCB_SDA_SET(); else SCCB_SDA_CLR();
        sccb_delay();
        SCCB_SCL_SET(); sccb_delay();
        SCCB_SCL_CLR(); sccb_delay();
    }
    SCCB_SDA_SET(); sccb_delay();
    SCCB_SCL_SET(); sccb_delay();
    uint8_t ack = SCCB_SDA_READ() ? 0 : 1;
    SCCB_SCL_CLR(); sccb_delay();
    return ack;
}

static uint8_t sccb_write_reg(uint16_t reg, uint8_t val) {
    uint8_t ack = 0;
    sccb_start();
    ack |= sccb_write_byte(OV5640_ADDR_WRITE);
    ack |= sccb_write_byte((reg >> 8) & 0xFF);
    ack |= sccb_write_byte(reg & 0xFF);
    ack |= sccb_write_byte(val);
    sccb_stop();
    return ack ? 0 : 1;
}

static uint8_t sccb_read_reg(uint16_t reg) {
    uint8_t val = 0;
    sccb_start();
    sccb_write_byte(OV5640_ADDR_WRITE);
    sccb_write_byte((reg >> 8) & 0xFF);
    sccb_write_byte(reg & 0xFF);
    sccb_stop();
    sccb_start();
    sccb_write_byte(OV5640_ADDR_READ);
    for (int i = 7; i >= 0; i--) {
        SCCB_SCL_SET(); sccb_delay();
        if (SCCB_SDA_READ()) val |= (1 << i);
        SCCB_SCL_CLR(); sccb_delay();
    }
    SCCB_SDA_SET(); sccb_delay();
    SCCB_SCL_SET(); sccb_delay();
    SCCB_SCL_CLR(); sccb_delay();
    sccb_stop();
    return val;
}

static void sccb_gpio_init(void) {
    GPIO_InitTypeDef gpio;
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOD, ENABLE);
    gpio.GPIO_Pin   = GPIO_Pin_6 | GPIO_Pin_7;
    gpio.GPIO_Mode  = GPIO_Mode_OUT;
    gpio.GPIO_OType = GPIO_OType_OD;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    gpio.GPIO_PuPd  = GPIO_PuPd_UP;
    GPIO_Init(GPIOD, &gpio);
    SCCB_SCL_SET();
    SCCB_SDA_SET();
}

/* ---- OV5640 init table (VGA RGB565 30fps) ---- */
static const struct { uint16_t reg; uint8_t val; } ov5640_init_table[] = {
    {0x3008, 0x82},
    {0x3035, 0x11}, {0x3036, 0x46}, {0x3037, 0x09}, {0x3108, 0x02},
    {0x3017, 0x7F}, {0x3018, 0xFC},
    {0x4300, 0x61},
    {0x3800, 0x00}, {0x3801, 0x00}, {0x3802, 0x00}, {0x3803, 0x04},
    {0x3804, 0x0A}, {0x3805, 0x3F}, {0x3806, 0x07}, {0x3807, 0x9B},
    {0x3808, 0x02}, {0x3809, 0x80}, {0x380A, 0x01}, {0x380B, 0xE0},
    {0x380C, 0x07}, {0x380D, 0x58}, {0x380E, 0x01}, {0x380F, 0xF0},
    {0x3006, 0x43}, {0x3A00, 0x38},
    {0xFFFF, 0x00}
};

static uint8_t      g_ov5640_ready = 0;
static OV5640_Err_t g_ov5640_err   = OV5640_OK;
static uint16_t     g_frame_w = 640, g_frame_h = 480;

/* QQVGA single buffer: 160*120*2 = 38.4KB (fits STM32F407 128KB SRAM) */
__attribute__((aligned(4)))
static uint8_t g_frame_buf0[160 * 120 * 2];
static uint8_t *g_ready_buf  = NULL;

static void dcmi_init(OV5640_Res_t res) {
    GPIO_InitTypeDef  gpio;
    DCMI_InitTypeDef  dcmi;
    DMA_InitTypeDef   dma;
    NVIC_InitTypeDef  nvic;

    RCC_AHB2PeriphClockCmd(RCC_AHB2Periph_DCMI, ENABLE);
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOA | RCC_AHB1Periph_GPIOB |
                           RCC_AHB1Periph_GPIOC, ENABLE);
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_DMA2, ENABLE);

    gpio.GPIO_Pin   = GPIO_Pin_4 | GPIO_Pin_6;
    gpio.GPIO_Mode  = GPIO_Mode_AF;
    gpio.GPIO_Speed = GPIO_Speed_100MHz;
    gpio.GPIO_OType = GPIO_OType_PP;
    gpio.GPIO_PuPd  = GPIO_PuPd_NOPULL;
    GPIO_Init(GPIOA, &gpio);
    GPIO_PinAFConfig(GPIOA, GPIO_PinSource4, GPIO_AF_DCMI);
    GPIO_PinAFConfig(GPIOA, GPIO_PinSource6, GPIO_AF_DCMI);

    gpio.GPIO_Pin = GPIO_Pin_6 | GPIO_Pin_7 | GPIO_Pin_8;
    GPIO_Init(GPIOB, &gpio);
    GPIO_PinAFConfig(GPIOB, GPIO_PinSource6, GPIO_AF_DCMI);
    GPIO_PinAFConfig(GPIOB, GPIO_PinSource7, GPIO_AF_DCMI);
    GPIO_PinAFConfig(GPIOB, GPIO_PinSource8, GPIO_AF_DCMI);

    gpio.GPIO_Pin = GPIO_Pin_6 | GPIO_Pin_7 | GPIO_Pin_8 | GPIO_Pin_9 | GPIO_Pin_11;
    GPIO_Init(GPIOC, &gpio);
    GPIO_PinAFConfig(GPIOC, GPIO_PinSource6,  GPIO_AF_DCMI);
    GPIO_PinAFConfig(GPIOC, GPIO_PinSource7,  GPIO_AF_DCMI);
    GPIO_PinAFConfig(GPIOC, GPIO_PinSource8,  GPIO_AF_DCMI);
    GPIO_PinAFConfig(GPIOC, GPIO_PinSource9,  GPIO_AF_DCMI);
    GPIO_PinAFConfig(GPIOC, GPIO_PinSource11, GPIO_AF_DCMI);

    DCMI_DeInit();
    dcmi.DCMI_CaptureMode    = DCMI_CaptureMode_Continuous;
    dcmi.DCMI_SynchroMode    = DCMI_SynchroMode_Hardware;
    dcmi.DCMI_PCKPolarity    = DCMI_PCKPolarity_Rising;
    dcmi.DCMI_VSPolarity     = DCMI_VSPolarity_High;
    dcmi.DCMI_HSPolarity     = DCMI_HSPolarity_High;
    dcmi.DCMI_CaptureRate    = DCMI_CaptureRate_All_Frame;
    dcmi.DCMI_ExtendedDataMode   = DCMI_ExtendedDataMode_8b;
    DCMI_Init(&dcmi);

    g_ready_buf  = g_frame_buf0;

    DMA_DeInit(DMA2_Stream1);
    dma.DMA_Channel            = DMA_Channel_1;
    dma.DMA_PeripheralBaseAddr = (uint32_t)&DCMI->DR;
    dma.DMA_Memory0BaseAddr    = (uint32_t)g_frame_buf0;
    dma.DMA_DIR                = DMA_DIR_PeripheralToMemory;
    dma.DMA_BufferSize         = g_frame_w * g_frame_h * 2 / 4;
    dma.DMA_PeripheralInc      = DMA_PeripheralInc_Disable;
    dma.DMA_MemoryInc          = DMA_MemoryInc_Enable;
    dma.DMA_PeripheralDataSize = DMA_PeripheralDataSize_Word;
    dma.DMA_MemoryDataSize     = DMA_MemoryDataSize_Word;
    dma.DMA_Mode               = DMA_Mode_Circular;
    dma.DMA_Priority           = DMA_Priority_High;
    dma.DMA_FIFOMode           = DMA_FIFOMode_Enable;
    dma.DMA_FIFOThreshold      = DMA_FIFOThreshold_Full;
    dma.DMA_MemoryBurst        = DMA_MemoryBurst_Single;
    dma.DMA_PeripheralBurst    = DMA_PeripheralBurst_Single;
    DMA_Init(DMA2_Stream1, &dma);

    nvic.NVIC_IRQChannel                   = DCMI_IRQn;
    nvic.NVIC_IRQChannelPreemptionPriority  = 5;
    nvic.NVIC_IRQChannelSubPriority         = 0;
    nvic.NVIC_IRQChannelCmd                 = ENABLE;
    NVIC_Init(&nvic);

    DCMI_ITConfig(DCMI_IT_FRAME, ENABLE);
    DMA_Cmd(DMA2_Stream1, ENABLE);
    DCMI_Cmd(ENABLE);
}

OV5640_Err_t ov5640_init(OV5640_Res_t res)
{
    uint16_t chip_id;
    int retry;

    printf("[OV5640] RST sequence...\r\n");

    /* Enable GPIOG clock BEFORE accessing PG9/PG10 (RST/PWDN) */
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOG, ENABLE);

    GPIO_ResetBits(GPIOG, GPIO_Pin_9 | GPIO_Pin_10);
    for (volatile int i = 0; i < 100000; i++) __NOP();
    GPIO_SetBits(GPIOG, GPIO_Pin_9);
    for (volatile int i = 0; i < 500000; i++) __NOP();

    printf("[OV5640] SCCB init...\r\n");
    sccb_gpio_init();

    /* Chip ID read with retry */
    chip_id = 0;
    for (retry = 0; retry < 3; retry++) {
        uint16_t id_high = sccb_read_reg(0x300A);
        uint16_t id_low  = sccb_read_reg(0x300B);
        chip_id = (id_high << 8) | id_low;
        printf("[OV5640] CHIP_ID read: 0x%04X (try %d)\r\n", chip_id, retry + 1);
        if (chip_id == OV5640_CHIP_ID_VAL) break;
        for (volatile int i = 0; i < 100000; i++) __NOP();
    }

    if (chip_id != OV5640_CHIP_ID_VAL) {
        printf("[OV5640] CHIP_ID MISMATCH: expected 0x%04X, got 0x%04X\r\n",
               OV5640_CHIP_ID_VAL, chip_id);
        g_ov5640_err = OV5640_ERR_CHIP_ID;
        return OV5640_ERR_CHIP_ID;
    }
    printf("[OV5640] CHIP_ID OK: 0x%04X\r\n", chip_id);

    printf("[OV5640] Soft reset...\r\n");
    sccb_write_reg(0x3008, 0x82);
    for (volatile int i = 0; i < 500000; i++) __NOP();

    printf("[OV5640] Loading reg table...\r\n");
    int i = 0;
    while (ov5640_init_table[i].reg != 0xFFFF) {
        if (!sccb_write_reg(ov5640_init_table[i].reg, ov5640_init_table[i].val)) {
            printf("[OV5640] SCCB WRITE FAIL @ idx=%d reg=0x%04X\r\n",
                   i, ov5640_init_table[i].reg);
            g_ov5640_err = OV5640_ERR_SCCB;
            return OV5640_ERR_SCCB;
        }
        i++;
    }
    printf("[OV5640] Reg table OK (%d regs)\r\n", i);

    if (res == OV5640_RES_QVGA) {
        /* QQVGA 160x120 to fit STM32F407 128KB SRAM */
        sccb_write_reg(0x3808, 0x00); sccb_write_reg(0x3809, 0xA0);  /* 160 */
        sccb_write_reg(0x380A, 0x00); sccb_write_reg(0x380B, 0x78);  /* 120 */
        g_frame_w = 160; g_frame_h = 120;
        printf("[OV5640] Resolution: 160x120 QQVGA\r\n");
    }

    printf("[OV5640] DCMI+DMA init...\r\n");
    dcmi_init(res);
    g_ov5640_ready = 1;
    g_ov5640_err   = OV5640_OK;
    printf("[OV5640] Init complete!\r\n");
    return OV5640_OK;
}

void ov5640_deinit(void) {
    DCMI_Cmd(DISABLE);
    DMA_Cmd(DMA2_Stream1, DISABLE);
    DCMI_DeInit();
    g_ov5640_ready = 0;
}

uint8_t ov5640_is_ready(void) { return g_ov5640_ready; }
OV5640_Err_t ov5640_get_error(void) { return g_ov5640_err; }
uint8_t* ov5640_get_frame_buffer(void) { return g_ready_buf; }
uint16_t ov5640_get_frame_width(void) { return g_frame_w; }
uint16_t ov5640_get_frame_height(void) { return g_frame_h; }

void ov5640_swap_buffers(void) {
    /* Single circular buffer — frame always in g_frame_buf0.
     * ISR just acknowledges the frame-complete interrupt.
     * For future: implement ping-pong with DMA half-transfer. */
}

#ifndef OV5640_H
#define OV5640_H

#include "config.h"

#define OV5640_ADDR_WRITE  0x78
#define OV5640_ADDR_READ   0x79
#define OV5640_CHIP_ID_REG 0x300A
#define OV5640_CHIP_ID_VAL 0x5640

typedef enum {
    OV5640_RES_QVGA = 0,
    OV5640_RES_VGA  = 1,
} OV5640_Res_t;

typedef enum {
    OV5640_OK          = 0,
    OV5640_ERR_SCCB    = 1,
    OV5640_ERR_CHIP_ID = 2,
    OV5640_ERR_DCMI    = 3,
    OV5640_ERR_DMA     = 4,
} OV5640_Err_t;

OV5640_Err_t ov5640_init(OV5640_Res_t res);
void        ov5640_deinit(void);
uint8_t     ov5640_is_ready(void);
OV5640_Err_t ov5640_get_error(void);
uint8_t*    ov5640_get_frame_buffer(void);
uint16_t    ov5640_get_frame_width(void);
uint16_t    ov5640_get_frame_height(void);
void        ov5640_swap_buffers(void);

#endif

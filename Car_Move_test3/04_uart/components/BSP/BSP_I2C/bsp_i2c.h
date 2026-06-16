#ifndef BSP_I2C_H
#define BSP_I2C_H

#include "bsp_config.h"

int  bsp_i2c_init(void);
int  bsp_i2c_write(uint8_t dev_addr, uint8_t reg_addr, uint8_t len, const uint8_t *data);
int  bsp_i2c_read(uint8_t dev_addr, uint8_t reg_addr, uint8_t len, uint8_t *buf);

#endif /* BSP_I2C_H */

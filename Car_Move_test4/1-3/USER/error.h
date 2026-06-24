#ifndef ERROR_H
#define ERROR_H

#include "config.h"

#define ERROR_GROUP_SYSTEM   0x00
#define ERROR_GROUP_OV5640   0x10
#define ERROR_GROUP_COMM     0x20
#define ERROR_GROUP_TRACK    0x30
#define ERROR_GROUP_MOTION   0x40

void     error_init(void);
void     error_set(uint8_t group, uint8_t code);
void     error_clear(uint8_t group);
uint8_t  error_get_current(void);
void     error_led_flash(void);

#endif

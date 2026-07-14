#ifndef BSP_MOTOR_IIC_H
#define BSP_MOTOR_IIC_H

#include "bsp_config.h"

/* I2C device address of the 4-channel motor driver module */
#define MOTOR_MODEL_ADDR    0x26

/* Register map */
typedef enum {
    /* Write registers */
    MOTOR_TYPE_REG      = 0x01,
    MOTOR_DEADZONE_REG  = 0x02,
    MOTOR_PLUSE_LINE_REG = 0x03,
    MOTOR_PLUSE_PHASE_REG = 0x04,
    WHEEL_DIA_REG       = 0x05,
    SPEED_CONTROL_REG   = 0x06,
    PWM_CONTROL_REG     = 0x07,

    /* Read registers */
    READ_TEN_M1_REG = 0x10,
    READ_TEN_M2_REG = 0x11,
    READ_TEN_M3_REG = 0x12,
    READ_TEN_M4_REG = 0x13,

    READ_ALLHIGH_M1_REG = 0x20,
    READ_ALLLOW_M1_REG  = 0x21,
    READ_ALLHIGH_M2_REG = 0x22,
    READ_ALLLOW_M2_REG  = 0x23,
    READ_ALLHIGH_M3_REG = 0x24,
    READ_ALLLOW_M3_REG  = 0x25,
    READ_ALLHIGH_M4_REG = 0x26,
    READ_ALLLOW_M4_REG  = 0x27,
} motor_reg_t;

extern int Encoder_Offset[4];
extern int Encoder_Now[4];

void motor_iic_init(void);
void control_speed(int16_t m1, int16_t m2, int16_t m3, int16_t m4);
void control_pwm(int16_t m1, int16_t m2, int16_t m3, int16_t m4);
void set_motor_type(uint8_t data);
void set_motor_deadzone(uint16_t data);
void set_pluse_line(uint16_t data);
void set_pluse_phase(uint16_t data);
void set_wheel_dis(float data);
void read_10ms_encoder(void);
void read_all_encoder(void);

#endif /* BSP_MOTOR_IIC_H */

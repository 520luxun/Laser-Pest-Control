#include "bsp_motor_iic.h"
#include "bsp_i2c.h"
#include <string.h>

int Encoder_Offset[4];
int Encoder_Now[4];

/* ---- Write helpers ---- */

static void write_reg_u8(uint8_t reg, uint8_t val)
{
    bsp_i2c_write(MOTOR_MODEL_ADDR, reg, 1, &val);
}

static void write_reg_u16(uint8_t reg, uint16_t val)
{
    uint8_t buf[2] = { (val >> 8) & 0xFF, val & 0xFF };
    bsp_i2c_write(MOTOR_MODEL_ADDR, reg, 2, buf);
}

/* ---- Public API ---- */

void motor_iic_init(void)
{
    bsp_i2c_init();
}

void set_motor_type(uint8_t data)
{
    write_reg_u8(MOTOR_TYPE_REG, data);
}

void set_motor_deadzone(uint16_t data)
{
    write_reg_u16(MOTOR_DEADZONE_REG, data);
}

void set_pluse_line(uint16_t data)
{
    write_reg_u16(MOTOR_PLUSE_LINE_REG, data);
}

void set_pluse_phase(uint16_t data)
{
    write_reg_u16(MOTOR_PLUSE_PHASE_REG, data);
}

void set_wheel_dis(float data)
{
    uint8_t bytes[4];
    memcpy(bytes, &data, sizeof(float));
    bsp_i2c_write(MOTOR_MODEL_ADDR, WHEEL_DIA_REG, 4, bytes);
}

void control_speed(int16_t m1, int16_t m2, int16_t m3, int16_t m4)
{
    uint8_t speed[8];
    speed[0] = (m1 >> 8) & 0xFF;
    speed[1] = m1 & 0xFF;
    speed[2] = (m2 >> 8) & 0xFF;
    speed[3] = m2 & 0xFF;
    speed[4] = (m3 >> 8) & 0xFF;
    speed[5] = m3 & 0xFF;
    speed[6] = (m4 >> 8) & 0xFF;
    speed[7] = m4 & 0xFF;
    for (int retry = 0; retry < 5; retry++) {
        if (bsp_i2c_write(MOTOR_MODEL_ADDR, SPEED_CONTROL_REG, 8, speed) == 0)
            break;
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}

void control_pwm(int16_t m1, int16_t m2, int16_t m3, int16_t m4)
{
    uint8_t pwm[8];
    pwm[0] = (m1 >> 8) & 0xFF;
    pwm[1] = m1 & 0xFF;
    pwm[2] = (m2 >> 8) & 0xFF;
    pwm[3] = m2 & 0xFF;
    pwm[4] = (m3 >> 8) & 0xFF;
    pwm[5] = m3 & 0xFF;
    pwm[6] = (m4 >> 8) & 0xFF;
    pwm[7] = m4 & 0xFF;
    for (int retry = 0; retry < 5; retry++) {
        if (bsp_i2c_write(MOTOR_MODEL_ADDR, PWM_CONTROL_REG, 8, pwm) == 0)
            break;
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}

void read_10ms_encoder(void)
{
    uint8_t buf[2];
    bsp_i2c_read(MOTOR_MODEL_ADDR, READ_TEN_M1_REG, 2, buf);
    Encoder_Offset[0] = (int16_t)(buf[0] << 8 | buf[1]);
    bsp_i2c_read(MOTOR_MODEL_ADDR, READ_TEN_M2_REG, 2, buf);
    Encoder_Offset[1] = (int16_t)(buf[0] << 8 | buf[1]);
    bsp_i2c_read(MOTOR_MODEL_ADDR, READ_TEN_M3_REG, 2, buf);
    Encoder_Offset[2] = (int16_t)(buf[0] << 8 | buf[1]);
    bsp_i2c_read(MOTOR_MODEL_ADDR, READ_TEN_M4_REG, 2, buf);
    Encoder_Offset[3] = (int16_t)(buf[0] << 8 | buf[1]);
}

void read_all_encoder(void)
{
    uint8_t buf_high[2], buf_low[2];
    bsp_i2c_read(MOTOR_MODEL_ADDR, READ_ALLHIGH_M1_REG, 2, buf_high);
    bsp_i2c_read(MOTOR_MODEL_ADDR, READ_ALLLOW_M1_REG, 2, buf_low);
    Encoder_Now[0] = (int32_t)(buf_high[0] << 24 | buf_high[1] << 16 | buf_low[0] << 8 | buf_low[1]);

    bsp_i2c_read(MOTOR_MODEL_ADDR, READ_ALLHIGH_M2_REG, 2, buf_high);
    bsp_i2c_read(MOTOR_MODEL_ADDR, READ_ALLLOW_M2_REG, 2, buf_low);
    Encoder_Now[1] = (int32_t)(buf_high[0] << 24 | buf_high[1] << 16 | buf_low[0] << 8 | buf_low[1]);

    bsp_i2c_read(MOTOR_MODEL_ADDR, READ_ALLHIGH_M3_REG, 2, buf_high);
    bsp_i2c_read(MOTOR_MODEL_ADDR, READ_ALLLOW_M3_REG, 2, buf_low);
    Encoder_Now[2] = (int32_t)(buf_high[0] << 24 | buf_high[1] << 16 | buf_low[0] << 8 | buf_low[1]);

    bsp_i2c_read(MOTOR_MODEL_ADDR, READ_ALLHIGH_M4_REG, 2, buf_high);
    bsp_i2c_read(MOTOR_MODEL_ADDR, READ_ALLLOW_M4_REG, 2, buf_low);
    Encoder_Now[3] = (int32_t)(buf_high[0] << 24 | buf_high[1] << 16 | buf_low[0] << 8 | buf_low[1]);
}

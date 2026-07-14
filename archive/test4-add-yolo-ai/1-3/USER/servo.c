#include "servo.h"

/* Runtime-adjustable center positions (default = SERVO_CENTER_US = 1500) */
static int16_t g_center_x = SERVO_CENTER_US;
static int16_t g_center_y = SERVO_CENTER_US;

void servo_init(void)
{
    GPIO_InitTypeDef        gpio;
    TIM_TimeBaseInitTypeDef tim;
    TIM_OCInitTypeDef       oc;

    /* ========== X轴: TIM2_CH1 (PA0) — APB1 ========== */
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM2, ENABLE);
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOA, ENABLE);

    GPIO_PinAFConfig(GPIOA, GPIO_PinSource0, GPIO_AF_TIM2);
    gpio.GPIO_Pin   = SERVO_X_PIN;
    gpio.GPIO_Mode  = GPIO_Mode_AF;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    gpio.GPIO_OType = GPIO_OType_PP;
    gpio.GPIO_PuPd  = GPIO_PuPd_UP;
    GPIO_Init(SERVO_GPIO_X, &gpio);

    /* TIM2 base: 1MHz (1us tick) */
    TIM_TimeBaseStructInit(&tim);
    tim.TIM_Prescaler     = SERVO_TIM_PRESCALER;
    tim.TIM_Period        = SERVO_TIM_PERIOD;
    tim.TIM_CounterMode   = TIM_CounterMode_Up;
    tim.TIM_ClockDivision = TIM_CKD_DIV1;
    TIM_TimeBaseInit(SERVO_TIM_X, &tim);

    /* CH1 — X轴 PWM mode 1 */
    TIM_OCStructInit(&oc);
    oc.TIM_OCMode      = TIM_OCMode_PWM1;
    oc.TIM_OutputState = TIM_OutputState_Enable;
    oc.TIM_Pulse       = SERVO_CENTER_US;
    oc.TIM_OCPolarity  = TIM_OCPolarity_High;
    TIM_OC1Init(SERVO_TIM_X, &oc);
    TIM_OC1PreloadConfig(SERVO_TIM_X, TIM_OCPreload_Enable);

    TIM_ARRPreloadConfig(SERVO_TIM_X, ENABLE);
    TIM_Cmd(SERVO_TIM_X, ENABLE);

    /* ========== Y轴: TIM1_CH2 (PE11) — APB2 ========== */
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_TIM1, ENABLE);
    RCC_AHB1PeriphClockCmd(RCC_AHB1Periph_GPIOE, ENABLE);

    GPIO_PinAFConfig(GPIOE, GPIO_PinSource11, GPIO_AF_TIM1);
    gpio.GPIO_Pin = SERVO_Y_PIN;
    GPIO_Init(SERVO_GPIO_Y, &gpio);

    /* TIM1 base: 1MHz (1us tick) */
    TIM_TimeBaseStructInit(&tim);
    tim.TIM_Prescaler     = SERVO_TIM_PRESCALER;
    tim.TIM_Period        = SERVO_TIM_PERIOD;
    tim.TIM_CounterMode   = TIM_CounterMode_Up;
    tim.TIM_ClockDivision = TIM_CKD_DIV1;
    TIM_TimeBaseInit(SERVO_TIM_Y, &tim);

    /* CH2 — Y轴 */
    TIM_OCStructInit(&oc);
    oc.TIM_OCMode      = TIM_OCMode_PWM1;
    oc.TIM_OutputState = TIM_OutputState_Enable;
    oc.TIM_Pulse       = SERVO_CENTER_US;
    oc.TIM_OCPolarity  = TIM_OCPolarity_High;
    TIM_OC2Init(SERVO_TIM_Y, &oc);
    TIM_OC2PreloadConfig(SERVO_TIM_Y, TIM_OCPreload_Enable);

    TIM_ARRPreloadConfig(SERVO_TIM_Y, ENABLE);
    TIM_CtrlPWMOutputs(SERVO_TIM_Y, ENABLE);
    TIM_Cmd(SERVO_TIM_Y, ENABLE);
}

void servo_set_x(int16_t pulse_us)
{
    if (pulse_us < SERVO_MIN_US) pulse_us = SERVO_MIN_US;
    if (pulse_us > SERVO_MAX_US) pulse_us = SERVO_MAX_US;
    TIM_SetCompare1(SERVO_TIM_X, (uint32_t)pulse_us);
}

void servo_set_y(int16_t pulse_us)
{
    if (pulse_us < SERVO_MIN_US) pulse_us = SERVO_MIN_US;
    if (pulse_us > SERVO_MAX_US) pulse_us = SERVO_MAX_US;
    TIM_SetCompare2(SERVO_TIM_Y, (uint32_t)pulse_us);
}

void servo_center(void)
{
    servo_set_x(g_center_x);
    servo_set_y(g_center_y);
}

void servo_set_center_x(int16_t pulse_us)
{
    g_center_x = pulse_us;
}

void servo_set_center_y(int16_t pulse_us)
{
    g_center_y = pulse_us;
}

/**
 * @file motor_driver.c
 * @brief STM32F103C8T6 H-bridge + TIM1 20 kHz PWM + TIM2/3/4 quadrature encoder driver.
 *
 * Hardware pin mapping:
 *   Motor 0: IN1=PB4, IN2=PB3, PWM=TIM1_CH3 (PA10), Encoder=TIM2 (PA0/PA1)
 *   Motor 1: IN1=PA3, IN2=PA2, PWM=TIM1_CH1 (PA8),  Encoder=TIM3 (PA6/PA7)
 *   Motor 2: IN1=PA4, IN2=PA5, PWM=TIM1_CH2 (PA9),  Encoder=TIM4 (PB6/PB7)
 */

#include "motor_driver.h"
#include "slave_config.h"
#include <math.h>

typedef struct {
    GPIO_TypeDef *in1_port;
    uint16_t      in1_pin;
    GPIO_TypeDef *in2_port;
    uint16_t      in2_pin;
    uint32_t      pwm_channel;
} MotorHwMap;

static const MotorHwMap kMotorMap[CELLUVEYOR_MOTORS_PER_CELL] = {
    { GPIOB, GPIO_PIN_4, GPIOB, GPIO_PIN_3, TIM_CHANNEL_3 }, /* Motor 0 */
    { GPIOA, GPIO_PIN_3, GPIOA, GPIO_PIN_2, TIM_CHANNEL_1 }, /* Motor 1 */
    { GPIOA, GPIO_PIN_4, GPIOA, GPIO_PIN_5, TIM_CHANNEL_2 }  /* Motor 2 */
};

static TIM_HandleTypeDef *s_pwm_tim = NULL;
static TIM_HandleTypeDef *s_enc_tim[CELLUVEYOR_MOTORS_PER_CELL] = { NULL, NULL, NULL };
static uint16_t           s_prev_cnt[CELLUVEYOR_MOTORS_PER_CELL] = { 0U, 0U, 0U };

void motor_driver_init(TIM_HandleTypeDef *pwm_tim,
                       TIM_HandleTypeDef *enc_tim0,
                       TIM_HandleTypeDef *enc_tim1,
                       TIM_HandleTypeDef *enc_tim2)
{
    s_pwm_tim    = pwm_tim;
    s_enc_tim[0] = enc_tim0;
    s_enc_tim[1] = enc_tim1;
    s_enc_tim[2] = enc_tim2;

    for (uint8_t i = 0U; i < CELLUVEYOR_MOTORS_PER_CELL; ++i) {
        if (s_enc_tim[i] != NULL) {
            __HAL_TIM_SET_COUNTER(s_enc_tim[i], 0U);
            s_prev_cnt[i] = 0U;
        }
    }

    motor_driver_stop_all();
}

void motor_driver_stop(uint8_t motor_idx)
{
    if ((motor_idx >= CELLUVEYOR_MOTORS_PER_CELL) || (s_pwm_tim == NULL)) {
        return;
    }

    const MotorHwMap *m = &kMotorMap[motor_idx];
    HAL_GPIO_WritePin(m->in1_port, m->in1_pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(m->in2_port, m->in2_pin, GPIO_PIN_RESET);
    __HAL_TIM_SET_COMPARE(s_pwm_tim, m->pwm_channel, 0U);
}

void motor_driver_stop_all(void)
{
    for (uint8_t i = 0U; i < CELLUVEYOR_MOTORS_PER_CELL; ++i) {
        motor_driver_stop(i);
    }
}

void motor_driver_set_duty(uint8_t motor_idx, float duty_norm)
{
    if ((motor_idx >= CELLUVEYOR_MOTORS_PER_CELL) || (s_pwm_tim == NULL)) {
        return;
    }

    if (fabsf(duty_norm) < 0.005f) {
        motor_driver_stop(motor_idx);
        return;
    }

    const MotorHwMap *m = &kMotorMap[motor_idx];
    float mag = fabsf(duty_norm);
    if (mag > 1.0f) {
        mag = 1.0f;
    }

    const uint32_t ccr = (uint32_t)(mag * (float)SLAVE_PWM_PERIOD_ARR);

    if (duty_norm > 0.0f) {
        /* Forward */
        HAL_GPIO_WritePin(m->in1_port, m->in1_pin, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(m->in2_port, m->in2_pin, GPIO_PIN_SET);
    } else {
        /* Reverse */
        HAL_GPIO_WritePin(m->in1_port, m->in1_pin, GPIO_PIN_SET);
        HAL_GPIO_WritePin(m->in2_port, m->in2_pin, GPIO_PIN_RESET);
    }

    __HAL_TIM_SET_COMPARE(s_pwm_tim, m->pwm_channel, ccr);
}

int16_t motor_driver_read_encoder_delta(uint8_t motor_idx)
{
    if ((motor_idx >= CELLUVEYOR_MOTORS_PER_CELL) || (s_enc_tim[motor_idx] == NULL)) {
        return 0;
    }

    const uint16_t cur   = (uint16_t)__HAL_TIM_GET_COUNTER(s_enc_tim[motor_idx]);
    const int16_t  delta = (int16_t)(cur - s_prev_cnt[motor_idx]);
    s_prev_cnt[motor_idx] = cur;
    return delta;
}

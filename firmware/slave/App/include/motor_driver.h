/**
 * @file motor_driver.h
 * @brief STM32 HAL hardware driver for 3 H-bridge DC motors (TIM1 20 kHz PWM)
 *        and 3 hardware quadrature encoders (TIM2, TIM3, TIM4).
 */

#ifndef MOTOR_DRIVER_H
#define MOTOR_DRIVER_H

#include "celluveyor_types.h"
#include "main.h"

#ifdef __cplusplus
extern "C" {
#endif

/** Initializes internal encoder snapshots and ensures all 3 motors are stopped. */
void motor_driver_init(TIM_HandleTypeDef *pwm_tim,
                       TIM_HandleTypeDef *enc_tim0,
                       TIM_HandleTypeDef *enc_tim1,
                       TIM_HandleTypeDef *enc_tim2);

/**
 * @brief Commands a single H-bridge motor with a normalized signed duty cycle [-1.0, +1.0].
 *
 * Positive values drive forward; negative values drive reverse; values near 0 brake/stop.
 */
void motor_driver_set_duty(uint8_t motor_idx, float duty_norm);

/** Stops a single motor by clearing IN1/IN2 and setting PWM compare register to 0. */
void motor_driver_stop(uint8_t motor_idx);

/** Stops all 3 motors immediately. */
void motor_driver_stop_all(void);

/**
 * @brief Reads signed quadrature count delta since the previous call (16-bit wrap-safe).
 *
 * Uses counter differencing rather than resetting CNT so no encoder edges are lost
 * between read and clear.
 */
int16_t motor_driver_read_encoder_delta(uint8_t motor_idx);

#ifdef __cplusplus
}
#endif

#endif /* MOTOR_DRIVER_H */

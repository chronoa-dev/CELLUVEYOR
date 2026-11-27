/**
 * @file slave_config.h
 * @brief Compile-time configuration for an STM32F103C8T6 hexagonal cell actuator node.
 *
 * Override SLAVE_NODE_ID at build time via: make SLAVE_ID=3
 */

#ifndef SLAVE_CONFIG_H
#define SLAVE_CONFIG_H

#include "celluveyor_types.h"

/** Unique 1-based node address on the CAN bus [1..10]. */
#ifndef SLAVE_NODE_ID
#define SLAVE_NODE_ID                   (1U)
#endif

/** Control loop execution period [ms] (100 Hz closed-loop tick, decoupled from 20 kHz PWM). */
#define SLAVE_CONTROL_PERIOD_MS         (10U)
#define SLAVE_CONTROL_DT_SEC            (0.01f)

/** Mechanical & encoder parameters (11 PPR x 4 quadrature x 35:1 gearbox = 1540 CPR). */
#define SLAVE_ENCODER_PPR               (11.0f)
#define SLAVE_QUADRATURE_MULT           (4.0f)
#define SLAVE_GEAR_RATIO                (35.0f)
#define SLAVE_COUNTS_PER_REV            (SLAVE_ENCODER_PPR * SLAVE_QUADRATURE_MULT * SLAVE_GEAR_RATIO)

/** Cell geometry: wheel pitch radius = 70 mm, omni-wheel radius = 29 mm (58 mm diameter). */
#define SLAVE_CELL_RADIUS_MM            (70.0f)
#define SLAVE_WHEEL_RADIUS_MM           (29.0f)

/** TIM1 PWM auto-reload value for 20 kHz @ 36 MHz TIM1CLK (PSC = 0, ARR = 1799). */
#define SLAVE_PWM_PRESCALER             (0U)
#define SLAVE_PWM_PERIOD_ARR            (1799U)

/** Nominal maximum no-load output shaft speed [RPM] used for feed-forward & clamping. */
#define SLAVE_MAX_VELOCITY_RPM          (170.0f)

/**
 * Enable closed-loop velocity PID + feed-forward (1) or pure open-loop feed-forward (0).
 * Keep enabled (1) for accurate omni-directional tracking under varying package loads.
 */
#ifndef SLAVE_VELOCITY_CLOSED_LOOP
#define SLAVE_VELOCITY_CLOSED_LOOP      (1U)
#endif

/** Position PID gains (input: wheel angle error [deg], output: normalized duty [-0.30..+0.30]). */
#define SLAVE_POS_PID_KP                (0.041f)
#define SLAVE_POS_PID_KI                (0.00015f)
#define SLAVE_POS_PID_KD                (0.00009f)
#define SLAVE_POS_MAX_DUTY              (0.30f)
#define SLAVE_POS_TOLERANCE_DEG         (3.0f)

/** Velocity PID gains (input: wheel speed error [RPM], output: duty correction [-0.60..+0.60]). */
#define SLAVE_VEL_PID_KP                (0.0040f)
#define SLAVE_VEL_PID_KI                (0.0150f)
#define SLAVE_VEL_PID_KD                (0.0002f)
#define SLAVE_VEL_PID_CORRECTION_MAX    (0.60f)

/** Capacity of ISR-to-main CAN RX ring buffer (power of 2). */
#define SLAVE_CAN_RX_RING_SIZE          (16U)

/** Capacity of deferred CAN ACK outbound queue. */
#define SLAVE_CAN_ACK_QUEUE_SIZE        (8U)

#endif /* SLAVE_CONFIG_H */

/**
 * @file pid_controller.h
 * @brief Discrete-time PID controller with integral anti-windup, clamping, and clean state reset.
 */

#ifndef PID_CONTROLLER_H
#define PID_CONTROLLER_H

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/** Tunable PID parameters and saturation bounds. */
typedef struct {
    float kp;
    float ki;
    float kd;
    float out_min;
    float out_max;
    float integral_min;
    float integral_max;
} PidConfig;

/** Runtime state for a single PID axis. */
typedef struct {
    PidConfig config;
    float     integral;
    float     prev_error;
    bool      initialized;
} PidController;

/** Initializes a PID controller with the given configuration and zeroed internal state. */
void pid_init(PidController *pid, const PidConfig *config);

/** Resets accumulated integral and derivative history to prevent windup spikes between moves. */
void pid_reset(PidController *pid);

/**
 * @brief Executes one discrete PID update step.
 *
 * @param pid Controller instance.
 * @param setpoint Desired target value.
 * @param measurement Current feedback value.
 * @param dt_sec Sample interval in seconds (must be > 0).
 * @return Clamped control output in [out_min, out_max].
 */
float pid_update(PidController *pid, float setpoint, float measurement, float dt_sec);

#ifdef __cplusplus
}
#endif

#endif /* PID_CONTROLLER_H */

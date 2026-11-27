/**
 * @file pid_controller.c
 * @brief Discrete PID controller implementation with clamping anti-windup.
 */

#include "pid_controller.h"
#include <stddef.h>

static float clampf(float value, float min_val, float max_val)
{
    if (value > max_val) {
        return max_val;
    }
    if (value < min_val) {
        return min_val;
    }
    return value;
}

void pid_init(PidController *pid, const PidConfig *config)
{
    if ((pid == NULL) || (config == NULL)) {
        return;
    }
    pid->config = *config;
    pid_reset(pid);
}

void pid_reset(PidController *pid)
{
    if (pid == NULL) {
        return;
    }
    pid->integral    = 0.0f;
    pid->prev_error  = 0.0f;
    pid->initialized = false;
}

float pid_update(PidController *pid, float setpoint, float measurement, float dt_sec)
{
    if ((pid == NULL) || (dt_sec <= 0.0f)) {
        return 0.0f;
    }

    const float error = setpoint - measurement;

    /* Proportional term */
    const float p_term = pid->config.kp * error;

    /* Integral term with symmetric clamping anti-windup */
    pid->integral = clampf(pid->integral + (error * dt_sec),
                           pid->config.integral_min,
                           pid->config.integral_max);
    const float i_term = pid->config.ki * pid->integral;

    /* Derivative term (suppressed on the first step after reset to avoid derivative kick) */
    float d_term = 0.0f;
    if (pid->initialized) {
        d_term = pid->config.kd * ((error - pid->prev_error) / dt_sec);
    } else {
        pid->initialized = true;
    }
    pid->prev_error = error;

    return clampf(p_term + i_term + d_term, pid->config.out_min, pid->config.out_max);
}

/**
 * @file slave_controller.h
 * @brief Non-blocking Slave actuator controller with deferred CAN ACK and 3-axis PID.
 *
 * Hardware-independent so the entire control state machine can be unit-tested on host.
 */

#ifndef SLAVE_CONTROLLER_H
#define SLAVE_CONTROLLER_H

#include "celluveyor_can_protocol.h"
#include "pid_controller.h"
#include "slave_config.h"

#ifdef __cplusplus
extern "C" {
#endif

/** Hardware interface callbacks injected by main.c (or mocked in host unit tests). */
typedef struct {
    CelluveyorStatus (*can_send)(const CanMessage *msg, void *ctx);
    void (*set_motor_duty)(uint8_t motor_idx, float duty_norm, void *ctx);
    void (*stop_all_motors)(void *ctx);
    int16_t (*read_encoder_delta)(uint8_t motor_idx, void *ctx);
    void *user_ctx;
} SlaveHardwareOps;

/** Internal motion operating sub-state. */
typedef enum {
    SLAVE_MOTION_IDLE     = 0U,
    SLAVE_MOTION_POSITION = 1U,
    SLAVE_MOTION_VELOCITY = 2U
} SlaveMotionMode;

/** Complete runtime context for a Slave cell controller. */
typedef struct {
    uint8_t          node_id;
    SlaveHardwareOps hw;

    bool             registered;
    uint8_t          system_state;
    uint8_t          operating_mode;
    SlaveMotionMode  motion_mode;

    /* Active targets */
    float            target_wheel_deg;
    float            wheel_angle_deg[CELLUVEYOR_MOTORS_PER_CELL];
    float            target_wheel_rpm[CELLUVEYOR_MOTORS_PER_CELL];
    float            measured_wheel_rpm[CELLUVEYOR_MOTORS_PER_CELL];

    /* Independent 3-axis PID controllers */
    PidController    pos_pid[CELLUVEYOR_MOTORS_PER_CELL];
    PidController    vel_pid[CELLUVEYOR_MOTORS_PER_CELL];

    /* Control loop scheduler */
    uint32_t         last_control_ms;
    bool             control_tick_started;

    /* Deferred CAN ACK queue (populated from RX handler, transmitted in main loop) */
    CanMessage       ack_queue[SLAVE_CAN_ACK_QUEUE_SIZE];
    uint8_t          ack_head;
    uint8_t          ack_tail;
    uint8_t          ack_count;
} SlaveController;

/** Initializes the Slave controller for a specific node_id [1..10]. */
void slave_controller_init(SlaveController *ctrl,
                           uint8_t node_id,
                           const SlaveHardwareOps *hw_ops);

/**
 * @brief Handles an incoming CAN frame addressed to this node (safe to call from main loop).
 *
 * Queues required ACKs into ack_queue rather than performing blocking bus transmits.
 */
void slave_controller_on_can_rx(SlaveController *ctrl, const CanMessage *msg);

/**
 * @brief Periodic non-blocking tick: flushes pending ACKs and runs the 100 Hz 3-axis PID loop.
 */
void slave_controller_tick(SlaveController *ctrl, uint32_t now_ms);

#ifdef __cplusplus
}
#endif

#endif /* SLAVE_CONTROLLER_H */

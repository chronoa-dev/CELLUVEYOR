/**
 * @file slave_controller.c
 * @brief Implementation of the non-blocking 3-axis Slave actuator controller.
 */

#include "slave_controller.h"
#include "omni_kinematics.h"
#include <math.h>
#include <string.h>

static float clamp_unit(float v)
{
    if (v > 1.0f) {
        return 1.0f;
    }
    if (v < -1.0f) {
        return -1.0f;
    }
    return v;
}

static void enqueue_ack(SlaveController *ctrl, uint16_t ack_std_id)
{
    if (ctrl->ack_count >= SLAVE_CAN_ACK_QUEUE_SIZE) {
        return;
    }

    CanMessage msg;
    CelluveyorStatus st;
    if (ack_std_id == CELLUVEYOR_CAN_ID_REGISTER_ACK) {
        st = celluveyor_can_pack_register_ack(ctrl->node_id, &msg);
    } else {
        st = celluveyor_can_pack_cmd_ack(ctrl->node_id, &msg);
    }

    if (st == CELLUVEYOR_OK) {
        ctrl->ack_queue[ctrl->ack_tail] = msg;
        ctrl->ack_tail = (uint8_t)((ctrl->ack_tail + 1U) % SLAVE_CAN_ACK_QUEUE_SIZE);
        ctrl->ack_count++;
    }
}

static void reset_motion_state(SlaveController *ctrl)
{
    ctrl->motion_mode      = SLAVE_MOTION_IDLE;
    ctrl->target_wheel_deg = 0.0f;

    for (uint8_t i = 0U; i < CELLUVEYOR_MOTORS_PER_CELL; ++i) {
        ctrl->wheel_angle_deg[i]    = 0.0f;
        ctrl->target_wheel_rpm[i]   = 0.0f;
        ctrl->measured_wheel_rpm[i] = 0.0f;
        pid_reset(&ctrl->pos_pid[i]);
        pid_reset(&ctrl->vel_pid[i]);
    }

    if (ctrl->hw.stop_all_motors != NULL) {
        ctrl->hw.stop_all_motors(ctrl->hw.user_ctx);
    }
}

void slave_controller_init(SlaveController *ctrl,
                           uint8_t node_id,
                           const SlaveHardwareOps *hw_ops)
{
    if ((ctrl == NULL) || (hw_ops == NULL)) {
        return;
    }

    (void)memset(ctrl, 0, sizeof(*ctrl));
    ctrl->node_id = node_id;
    ctrl->hw      = *hw_ops;

    const PidConfig pos_cfg = {
        .kp           = SLAVE_POS_PID_KP,
        .ki           = SLAVE_POS_PID_KI,
        .kd           = SLAVE_POS_PID_KD,
        .out_min      = -SLAVE_POS_MAX_DUTY,
        .out_max      =  SLAVE_POS_MAX_DUTY,
        .integral_min = -500.0f,
        .integral_max =  500.0f
    };

    const PidConfig vel_cfg = {
        .kp           = SLAVE_VEL_PID_KP,
        .ki           = SLAVE_VEL_PID_KI,
        .kd           = SLAVE_VEL_PID_KD,
        .out_min      = -SLAVE_VEL_PID_CORRECTION_MAX,
        .out_max      =  SLAVE_VEL_PID_CORRECTION_MAX,
        .integral_min = -40.0f,
        .integral_max =  40.0f
    };

    for (uint8_t i = 0U; i < CELLUVEYOR_MOTORS_PER_CELL; ++i) {
        pid_init(&ctrl->pos_pid[i], &pos_cfg);
        pid_init(&ctrl->vel_pid[i], &vel_cfg);
    }

    reset_motion_state(ctrl);
}

static void apply_motion_command(SlaveController *ctrl, const CanMotionCommand *cmd)
{
    /* Stop command */
    if ((cmd->rotation_deg == 0) && (cmd->velocity_rpm == 0)) {
        reset_motion_state(ctrl);
        return;
    }

    /* Position / in-place rotation command */
    if (cmd->rotation_deg != 0) {
        reset_motion_state(ctrl);
        ctrl->target_wheel_deg = omni_package_deg_to_wheel_deg((float)cmd->rotation_deg,
                                                               SLAVE_CELL_RADIUS_MM,
                                                               SLAVE_WHEEL_RADIUS_MM);
        ctrl->motion_mode = SLAVE_MOTION_POSITION;
        return;
    }

    /* Velocity command */
    if (ctrl->operating_mode == (uint8_t)CELLUVEYOR_MODE_TEST) {
        /* Signed RPM applied identically across all 3 wheels (supports reverse < 0!) */
        for (uint8_t i = 0U; i < CELLUVEYOR_MOTORS_PER_CELL; ++i) {
            ctrl->target_wheel_rpm[i] = (float)cmd->velocity_rpm;
            pid_reset(&ctrl->vel_pid[i]);
        }
    } else {
        /* Planar omnidirectional translation (AUTO / MANUAL) */
        omni_compute_translation_rpm((float)cmd->heading_deg,
                                     (float)cmd->velocity_rpm,
                                     ctrl->target_wheel_rpm);
        for (uint8_t i = 0U; i < CELLUVEYOR_MOTORS_PER_CELL; ++i) {
            pid_reset(&ctrl->vel_pid[i]);
        }
    }

    ctrl->motion_mode = SLAVE_MOTION_VELOCITY;
}

void slave_controller_on_can_rx(SlaveController *ctrl, const CanMessage *msg)
{
    if ((ctrl == NULL) || (msg == NULL)) {
        return;
    }

    /* 1. Bus registration ping */
    if (msg->std_id == CELLUVEYOR_CAN_ID_REGISTER_REQ) {
        uint8_t target_id = 0U;
        if ((celluveyor_can_unpack_node_id(msg, &target_id) == CELLUVEYOR_OK) &&
            (target_id == ctrl->node_id)) {
            ctrl->registered = true;
            enqueue_ack(ctrl, CELLUVEYOR_CAN_ID_REGISTER_ACK);
        }
        return;
    }

    /* 2. State / Mode broadcast */
    if (msg->std_id == CELLUVEYOR_CAN_ID_STATE_CMD) {
        CanStateCommand st_cmd;
        if ((celluveyor_can_unpack_state_cmd(msg, &st_cmd) == CELLUVEYOR_OK) &&
            (st_cmd.node_id == ctrl->node_id)) {
            ctrl->system_state   = st_cmd.state;
            ctrl->operating_mode = st_cmd.mode;
            if (ctrl->system_state != (uint8_t)CELLUVEYOR_STATE_RUNNING) {
                reset_motion_state(ctrl);
            }
            enqueue_ack(ctrl, CELLUVEYOR_CAN_ID_CMD_ACK);
        }
        return;
    }

    /* 3. Motion command */
    if (msg->std_id == CELLUVEYOR_CAN_ID_MOTION_CMD) {
        CanMotionCommand mot_cmd;
        if ((celluveyor_can_unpack_motion_cmd(msg, &mot_cmd) == CELLUVEYOR_OK) &&
            (mot_cmd.node_id == ctrl->node_id)) {
            if (ctrl->system_state == (uint8_t)CELLUVEYOR_STATE_RUNNING) {
                apply_motion_command(ctrl, &mot_cmd);
            } else {
                reset_motion_state(ctrl);
            }
            enqueue_ack(ctrl, CELLUVEYOR_CAN_ID_CMD_ACK);
        }
    }
}

static void run_control_step(SlaveController *ctrl)
{
    if ((ctrl->hw.read_encoder_delta == NULL) || (ctrl->hw.set_motor_duty == NULL)) {
        return;
    }

    /* Always sample all 3 encoders to prevent 16-bit counter wrap accumulation */
    int16_t deltas[CELLUVEYOR_MOTORS_PER_CELL];
    for (uint8_t i = 0U; i < CELLUVEYOR_MOTORS_PER_CELL; ++i) {
        deltas[i] = ctrl->hw.read_encoder_delta(i, ctrl->hw.user_ctx);
        ctrl->measured_wheel_rpm[i] =
            ((float)deltas[i] * 60.0f) / (SLAVE_COUNTS_PER_REV * SLAVE_CONTROL_DT_SEC);
    }

    if ((ctrl->system_state != (uint8_t)CELLUVEYOR_STATE_RUNNING) ||
        (ctrl->motion_mode == SLAVE_MOTION_IDLE)) {
        return;
    }

    if (ctrl->motion_mode == SLAVE_MOTION_POSITION) {
        bool all_settled = true;
        for (uint8_t i = 0U; i < CELLUVEYOR_MOTORS_PER_CELL; ++i) {
            ctrl->wheel_angle_deg[i] += ((float)deltas[i] * 360.0f) / SLAVE_COUNTS_PER_REV;
            const float err_deg = ctrl->target_wheel_deg - ctrl->wheel_angle_deg[i];

            if (fabsf(err_deg) > SLAVE_POS_TOLERANCE_DEG) {
                all_settled = false;
                const float duty = pid_update(&ctrl->pos_pid[i],
                                              ctrl->target_wheel_deg,
                                              ctrl->wheel_angle_deg[i],
                                              SLAVE_CONTROL_DT_SEC);
                ctrl->hw.set_motor_duty(i, duty, ctrl->hw.user_ctx);
            } else {
                ctrl->hw.set_motor_duty(i, 0.0f, ctrl->hw.user_ctx);
            }
        }

        if (all_settled) {
            reset_motion_state(ctrl);
        }
        return;
    }

    if (ctrl->motion_mode == SLAVE_MOTION_VELOCITY) {
        for (uint8_t i = 0U; i < CELLUVEYOR_MOTORS_PER_CELL; ++i) {
            const float target = ctrl->target_wheel_rpm[i];
            if (fabsf(target) < 0.5f) {
                ctrl->hw.set_motor_duty(i, 0.0f, ctrl->hw.user_ctx);
                pid_reset(&ctrl->vel_pid[i]);
                continue;
            }

            const float ff_duty = target / SLAVE_MAX_VELOCITY_RPM;
#if (SLAVE_VELOCITY_CLOSED_LOOP != 0U)
            const float corr = pid_update(&ctrl->vel_pid[i],
                                          target,
                                          ctrl->measured_wheel_rpm[i],
                                          SLAVE_CONTROL_DT_SEC);
            const float duty = clamp_unit(ff_duty + corr);
#else
            const float duty = clamp_unit(ff_duty);
#endif
            ctrl->hw.set_motor_duty(i, duty, ctrl->hw.user_ctx);
        }
    }
}

void slave_controller_tick(SlaveController *ctrl, uint32_t now_ms)
{
    if (ctrl == NULL) {
        return;
    }

    /* 1. Flush deferred CAN ACKs safely outside ISR context */
    while ((ctrl->ack_count > 0U) && (ctrl->hw.can_send != NULL)) {
        const CanMessage *ack = &ctrl->ack_queue[ctrl->ack_head];
        if (ctrl->hw.can_send(ack, ctrl->hw.user_ctx) == CELLUVEYOR_OK) {
            ctrl->ack_head = (uint8_t)((ctrl->ack_head + 1U) % SLAVE_CAN_ACK_QUEUE_SIZE);
            ctrl->ack_count--;
        } else {
            break; /* Mailboxes busy; retry on next main-loop pass */
        }
    }

    /* 2. Run deterministic 100 Hz closed-loop control step */
    if (!ctrl->control_tick_started) {
        ctrl->control_tick_started = true;
        ctrl->last_control_ms      = now_ms;
        return;
    }

    if ((uint32_t)(now_ms - ctrl->last_control_ms) >= SLAVE_CONTROL_PERIOD_MS) {
        ctrl->last_control_ms += SLAVE_CONTROL_PERIOD_MS;
        run_control_step(ctrl);
    }
}

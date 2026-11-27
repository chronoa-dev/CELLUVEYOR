/**
 * @file master_controller.c
 * @brief Non-blocking Master FSM and acknowledged CAN transaction queue implementation.
 */

#include "master_controller.h"
#include <string.h>

static bool tx_queue_push(MasterController *ctrl,
                          const CanMessage *msg,
                          uint16_t expected_ack_id,
                          uint8_t expected_node_id)
{
    if (ctrl->tx_count >= MASTER_CAN_TX_QUEUE_CAPACITY) {
        return false;
    }

    MasterCanTxItem *slot = &ctrl->tx_queue[ctrl->tx_tail];
    slot->msg              = *msg;
    slot->expected_ack_id  = expected_ack_id;
    slot->expected_node_id = expected_node_id;

    ctrl->tx_tail = (uint8_t)((ctrl->tx_tail + 1U) % MASTER_CAN_TX_QUEUE_CAPACITY);
    ctrl->tx_count++;
    return true;
}

static void tx_queue_pop(MasterController *ctrl)
{
    if (ctrl->tx_count == 0U) {
        return;
    }
    ctrl->tx_head = (uint8_t)((ctrl->tx_head + 1U) % MASTER_CAN_TX_QUEUE_CAPACITY);
    ctrl->tx_count--;
    ctrl->tx_in_flight = false;
    ctrl->tx_retries   = 0U;
}

static void tx_queue_clear(MasterController *ctrl)
{
    ctrl->tx_head      = 0U;
    ctrl->tx_tail      = 0U;
    ctrl->tx_count     = 0U;
    ctrl->tx_in_flight = false;
    ctrl->tx_retries   = 0U;
}

static void enqueue_registration_sweep(MasterController *ctrl)
{
    tx_queue_clear(ctrl);
    ctrl->registered_nodes = 0U;
    ctrl->fsm_state        = MASTER_FSM_REGISTERING;

    for (uint8_t id = 1U; id <= CELLUVEYOR_NUM_CELLS; ++id) {
        CanMessage msg;
        if (celluveyor_can_pack_register_req(id, &msg) == CELLUVEYOR_OK) {
            (void)tx_queue_push(ctrl, &msg, CELLUVEYOR_CAN_ID_REGISTER_ACK, id);
        }
    }
}

static void enqueue_state_broadcast(MasterController *ctrl, uint8_t state, uint8_t mode)
{
    for (uint8_t id = 1U; id <= CELLUVEYOR_NUM_CELLS; ++id) {
        CanStateCommand st_cmd = {
            .node_id = id,
            .state   = state,
            .mode    = mode
        };
        CanMessage msg;
        if (celluveyor_can_pack_state_cmd(&st_cmd, &msg) == CELLUVEYOR_OK) {
            (void)tx_queue_push(ctrl, &msg, CELLUVEYOR_CAN_ID_CMD_ACK, id);
        }
    }
    ctrl->synced_state      = state;
    ctrl->synced_mode       = mode;
    ctrl->state_synced_once = true;
}

static void enqueue_stop_all_cells(MasterController *ctrl)
{
    for (uint8_t id = 1U; id <= CELLUVEYOR_NUM_CELLS; ++id) {
        CanMotionCommand stop_cmd = {
            .node_id      = id,
            .rotation_deg = 0,
            .heading_deg  = 0,
            .velocity_rpm = 0
        };
        CanMessage msg;
        if (celluveyor_can_pack_motion_cmd(&stop_cmd, &msg) == CELLUVEYOR_OK) {
            (void)tx_queue_push(ctrl, &msg, CELLUVEYOR_CAN_ID_CMD_ACK, id);
        }
    }
    ctrl->cells_stopped = true;
}

static void enqueue_motion_plan(MasterController *ctrl, const HexMotionPlan *plan)
{
    for (uint8_t id = 1U; id <= CELLUVEYOR_NUM_CELLS; ++id) {
        CanMotionCommand cmd = {
            .node_id      = id,
            .rotation_deg = 0,
            .heading_deg  = plan->cells[id].active ? plan->cells[id].heading_deg : 0,
            .velocity_rpm = plan->cells[id].active ? plan->cells[id].velocity_rpm : 0
        };
        CanMessage msg;
        if (celluveyor_can_pack_motion_cmd(&cmd, &msg) == CELLUVEYOR_OK) {
            (void)tx_queue_push(ctrl, &msg, CELLUVEYOR_CAN_ID_CMD_ACK, id);
        }
    }
    ctrl->cells_stopped = false;
}

void master_controller_init(MasterController *ctrl,
                            MasterCanSendFn can_send_fn,
                            void *user_ctx)
{
    if (ctrl == NULL) {
        return;
    }

    (void)memset(ctrl, 0, sizeof(*ctrl));
    ctrl->can_send      = can_send_fn;
    ctrl->can_ctx       = user_ctx;
    ctrl->cells_stopped = true;

    enqueue_registration_sweep(ctrl);
}

void master_controller_on_uart_cmd(MasterController *ctrl,
                                   const UartCommandFrame *cmd,
                                   uint32_t now_ms)
{
    (void)now_ms;
    if ((ctrl == NULL) || (cmd == NULL)) {
        return;
    }

    /* Ignore host motion commands until all 10 Slave nodes have registered */
    if ((ctrl->fsm_state == MASTER_FSM_REGISTERING) || (ctrl->fsm_state == MASTER_FSM_FAULT)) {
        return;
    }

    /* Synchronize State/Mode whenever either changes */
    if (!ctrl->state_synced_once ||
        (cmd->state != ctrl->synced_state) ||
        (cmd->mode != ctrl->synced_mode)) {
        enqueue_state_broadcast(ctrl, cmd->state, cmd->mode);
    }

    /* Immediate stop handling */
    if (cmd->state != (uint8_t)CELLUVEYOR_STATE_RUNNING) {
        ctrl->has_active_plan    = false;
        ctrl->last_test_ctrl     = 0;
        ctrl->last_test_setpoint = 0;
        ctrl->fsm_state          = MASTER_FSM_IDLE;
        if (!ctrl->cells_stopped) {
            enqueue_stop_all_cells(ctrl);
        }
        return;
    }

    /* TEST mode */
    if (cmd->mode == (uint8_t)CELLUVEYOR_MODE_TEST) {
        ctrl->fsm_state       = MASTER_FSM_TEST;
        ctrl->has_active_plan = false;

        const int16_t test_ctrl = cmd->pos_x_or_test_ctrl;
        const int16_t setpoint  = cmd->angle_or_setpoint;

        if ((test_ctrl != ctrl->last_test_ctrl) || (setpoint != ctrl->last_test_setpoint)) {
            int16_t rot_deg = 0;
            int16_t vel_rpm = 0;

            if (test_ctrl == (int16_t)CELLUVEYOR_TEST_POSITION) {
                rot_deg = setpoint;
            } else if (test_ctrl == (int16_t)CELLUVEYOR_TEST_VELOCITY) {
                vel_rpm = setpoint;
            }

            for (uint8_t id = 1U; id <= CELLUVEYOR_NUM_CELLS; ++id) {
                CanMotionCommand test_cmd = {
                    .node_id      = id,
                    .rotation_deg = rot_deg,
                    .heading_deg  = 0,
                    .velocity_rpm = vel_rpm
                };
                CanMessage msg;
                if (celluveyor_can_pack_motion_cmd(&test_cmd, &msg) == CELLUVEYOR_OK) {
                    (void)tx_queue_push(ctrl, &msg, CELLUVEYOR_CAN_ID_CMD_ACK, id);
                }
            }

            ctrl->last_test_ctrl     = test_ctrl;
            ctrl->last_test_setpoint = setpoint;
            ctrl->cells_stopped      = (rot_deg == 0) && (vel_rpm == 0);
        }
        return;
    }

    /* AUTO or MANUAL mode */
    if ((cmd->mode == (uint8_t)CELLUVEYOR_MODE_AUTO) ||
        (cmd->mode == (uint8_t)CELLUVEYOR_MODE_MANUAL)) {
        /* Start a new path whenever a valid path prefix is sent */
        if (celluveyor_is_valid_cell_id((int32_t)cmd->path[0])) {
            HexMotionPlan plan;
            if (hex_grid_build_motion_plan(cmd->path,
                                           MASTER_CRUISE_VELOCITY_RPM,
                                           MASTER_APPROACH_VELOCITY_RPM,
                                           &plan) == CELLUVEYOR_OK) {
                ctrl->active_plan     = plan;
                ctrl->has_active_plan = true;
                ctrl->fsm_state       = MASTER_FSM_EXECUTING_PATH;
                enqueue_motion_plan(ctrl, &plan);
            }
            return;
        }

        /* While executing a path, check if package has reached destination coordinate */
        if (ctrl->has_active_plan &&
            (cmd->pos_x_or_test_ctrl == (int16_t)ctrl->active_plan.destination_coord.x) &&
            (cmd->pos_y == (int16_t)ctrl->active_plan.destination_coord.y)) {
            enqueue_stop_all_cells(ctrl);

#if (MASTER_ENABLE_ANGLE_ALIGNMENT != 0U)
            const int16_t rot_err = (int16_t)(MASTER_ANGLE_TARGET_DEG - cmd->angle_or_setpoint);
            if ((rot_err > MASTER_ANGLE_TOLERANCE_DEG) || (rot_err < -MASTER_ANGLE_TOLERANCE_DEG)) {
                CanMotionCommand align_cmd = {
                    .node_id      = ctrl->active_plan.destination_cell_id,
                    .rotation_deg = rot_err,
                    .heading_deg  = 0,
                    .velocity_rpm = 0
                };
                CanMessage msg;
                if (celluveyor_can_pack_motion_cmd(&align_cmd, &msg) == CELLUVEYOR_OK) {
                    (void)tx_queue_push(ctrl, &msg, CELLUVEYOR_CAN_ID_CMD_ACK, align_cmd.node_id);
                }
            }
#endif

            ctrl->has_active_plan = false;
            ctrl->fsm_state       = MASTER_FSM_IDLE;
        }
    }
}

void master_controller_on_can_rx(MasterController *ctrl, const CanMessage *msg)
{
    if ((ctrl == NULL) || (msg == NULL) || !ctrl->tx_in_flight || (ctrl->tx_count == 0U)) {
        return;
    }

    uint8_t ack_node = 0U;
    if (celluveyor_can_unpack_node_id(msg, &ack_node) != CELLUVEYOR_OK) {
        return;
    }

    const MasterCanTxItem *head = &ctrl->tx_queue[ctrl->tx_head];
    if ((msg->std_id == head->expected_ack_id) && (ack_node == head->expected_node_id)) {
        if (head->expected_ack_id == CELLUVEYOR_CAN_ID_REGISTER_ACK) {
            ctrl->registered_nodes++;
        }
        tx_queue_pop(ctrl);

        if ((ctrl->fsm_state == MASTER_FSM_REGISTERING) &&
            (ctrl->registered_nodes >= CELLUVEYOR_NUM_CELLS) &&
            (ctrl->tx_count == 0U)) {
            ctrl->fsm_state = MASTER_FSM_IDLE;
        }
    }
}

void master_controller_tick(MasterController *ctrl, uint32_t now_ms)
{
    if ((ctrl == NULL) || (ctrl->can_send == NULL)) {
        return;
    }

    /* Periodic recovery from FAULT state by re-running CAN bus registration */
    if (ctrl->fsm_state == MASTER_FSM_FAULT) {
        if ((uint32_t)(now_ms - ctrl->fault_timestamp_ms) >= MASTER_FAULT_RETRY_INTERVAL_MS) {
            enqueue_registration_sweep(ctrl);
        }
        return;
    }

    if (ctrl->tx_count == 0U) {
        return;
    }

    MasterCanTxItem *head = &ctrl->tx_queue[ctrl->tx_head];

    if (!ctrl->tx_in_flight) {
        if (ctrl->can_send(&head->msg, ctrl->can_ctx) == CELLUVEYOR_OK) {
            ctrl->tx_in_flight  = true;
            ctrl->tx_sent_at_ms = now_ms;
        } else {
            ctrl->fault_node_id      = head->expected_node_id;
            ctrl->fault_timestamp_ms = now_ms;
            ctrl->fsm_state          = MASTER_FSM_FAULT;
            tx_queue_clear(ctrl);
        }
        return;
    }

    /* Check for ACK timeout and retry up to MASTER_CAN_MAX_RETRIES */
    if ((uint32_t)(now_ms - ctrl->tx_sent_at_ms) >= MASTER_CAN_ACK_TIMEOUT_MS) {
        if (ctrl->tx_retries < MASTER_CAN_MAX_RETRIES) {
            ctrl->tx_retries++;
            ctrl->tx_sent_at_ms = now_ms;
            (void)ctrl->can_send(&head->msg, ctrl->can_ctx);
        } else {
            ctrl->fault_node_id      = head->expected_node_id;
            ctrl->fault_timestamp_ms = now_ms;
            ctrl->fsm_state          = MASTER_FSM_FAULT;
            tx_queue_clear(ctrl);
        }
    }
}

bool master_controller_is_ready(const MasterController *ctrl)
{
    if (ctrl == NULL) {
        return false;
    }
    return (ctrl->fsm_state != MASTER_FSM_REGISTERING) &&
           (ctrl->fsm_state != MASTER_FSM_FAULT);
}

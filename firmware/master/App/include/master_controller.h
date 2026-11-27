/**
 * @file master_controller.h
 * @brief Non-blocking Master Finite State Machine (FSM) and acknowledged CAN transaction manager.
 *
 * Completely decoupled from STM32 HAL via the MasterCanSendFn callback so the entire
 * coordination state machine can be exhaustively verified in host unit tests.
 */

#ifndef MASTER_CONTROLLER_H
#define MASTER_CONTROLLER_H

#include "celluveyor_can_protocol.h"
#include "celluveyor_uart_protocol.h"
#include "hex_grid.h"
#include "master_config.h"

#ifdef __cplusplus
extern "C" {
#endif

/** Callback signature used to transmit a single CAN frame onto the physical bus. */
typedef CelluveyorStatus (*MasterCanSendFn)(const CanMessage *msg, void *user_ctx);

/** High-level Master coordinator FSM states. */
typedef enum {
    MASTER_FSM_REGISTERING    = 0U, /**< Discovering & handshaking with Slaves 1..10 on CAN. */
    MASTER_FSM_IDLE           = 1U, /**< All Slaves online; ready for host commands. */
    MASTER_FSM_EXECUTING_PATH = 2U, /**< Actively routing a package to destination_coord. */
    MASTER_FSM_TEST           = 3U, /**< Driving all cells in diagnostic TEST mode. */
    MASTER_FSM_FAULT          = 4U  /**< CAN ACK timeout or bus error detected. */
} MasterFsmState;

/** Single outbound CAN transaction awaiting acknowledgement. */
typedef struct {
    CanMessage msg;
    uint16_t   expected_ack_id;
    uint8_t    expected_node_id;
} MasterCanTxItem;

/** Master coordinator runtime context. */
typedef struct {
    MasterCanSendFn can_send;
    void           *can_ctx;

    MasterFsmState  fsm_state;
    uint8_t         registered_nodes;
    uint8_t         fault_node_id;
    uint32_t        fault_timestamp_ms;

    /* Last synchronized host state/mode */
    uint8_t         synced_state;
    uint8_t         synced_mode;
    bool            state_synced_once;
    bool            cells_stopped;

    /* Latest TEST parameters */
    int16_t         last_test_ctrl;
    int16_t         last_test_setpoint;

    /* Active path tracking */
    HexMotionPlan   active_plan;
    bool            has_active_plan;

    /* Non-blocking CAN TX queue with ACK timeout/retry */
    MasterCanTxItem tx_queue[MASTER_CAN_TX_QUEUE_CAPACITY];
    uint8_t         tx_head;
    uint8_t         tx_tail;
    uint8_t         tx_count;
    bool            tx_in_flight;
    uint32_t        tx_sent_at_ms;
    uint8_t         tx_retries;
} MasterController;

/**
 * @brief Initializes the Master coordinator and queues initial CAN registration pings (nodes 1..10).
 */
void master_controller_init(MasterController *ctrl,
                            MasterCanSendFn can_send_fn,
                            void *user_ctx);

/**
 * @brief Processes a newly decoded UART command frame received from the host PC.
 */
void master_controller_on_uart_cmd(MasterController *ctrl,
                                   const UartCommandFrame *cmd,
                                   uint32_t now_ms);

/**
 * @brief Processes an incoming CAN frame received from any Slave node.
 */
void master_controller_on_can_rx(MasterController *ctrl, const CanMessage *msg);

/**
 * @brief Periodic non-blocking tick; advances the CAN TX queue, timeouts, and fault recovery.
 */
void master_controller_tick(MasterController *ctrl, uint32_t now_ms);

/**
 * @brief Returns true if all 10 Slave nodes have completed CAN registration.
 */
bool master_controller_is_ready(const MasterController *ctrl);

#ifdef __cplusplus
}
#endif

#endif /* MASTER_CONTROLLER_H */

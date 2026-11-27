/**
 * @file test_main.c
 * @brief Host-side C unit test suite for CELLUVEYOR firmware modules.
 *
 * Verifies UART CRC-8 framing & stream resync, CAN Big-Endian serialization,
 * hexagonal grid corridor planning, 3-wheel omni kinematics, discrete PID,
 * and Master/Slave non-blocking FSMs without requiring target STM32 hardware.
 */

#include "test_framework.h"
#include "celluveyor_can_protocol.h"
#include "celluveyor_uart_protocol.h"
#include "hex_grid.h"
#include "master_controller.h"
#include "omni_kinematics.h"
#include "pid_controller.h"
#include "slave_controller.h"
#include <string.h>

/* -------------------------------------------------------------------------- */
/* 1. UART Protocol & CRC-8/SMBUS Tests                                       */
/* -------------------------------------------------------------------------- */

static int test_crc8_standard_check_vector(void)
{
    const uint8_t msg[9] = { '1', '2', '3', '4', '5', '6', '7', '8', '9' };
    ASSERT_EQ_INT(0xF4, celluveyor_crc8_smbus(msg, sizeof(msg)));
    return 0;
}

static int test_uart_encode_decode_roundtrip(void)
{
    const UartCommandFrame tx = {
        .state              = CELLUVEYOR_STATE_RUNNING,
        .mode               = CELLUVEYOR_MODE_AUTO,
        .angle_or_setpoint  = -45,
        .pos_x_or_test_ctrl = 2,
        .pos_y              = 4,
        .path               = { 1, 4, 7, 9 },
        .reserved           = 0
    };

    uint8_t wire[CELLUVEYOR_UART_FRAME_SIZE];
    ASSERT_EQ_INT(CELLUVEYOR_OK, celluveyor_uart_encode(&tx, wire, sizeof(wire)));
    ASSERT_EQ_INT(0xAA, wire[0]);
    ASSERT_EQ_INT(0x55, wire[1]);
    ASSERT_EQ_INT(0xD3, wire[4]); /* -45 low byte */
    ASSERT_EQ_INT(0xFF, wire[5]); /* -45 high byte */

    UartCommandFrame rx;
    ASSERT_EQ_INT(CELLUVEYOR_OK, celluveyor_uart_decode(wire, sizeof(wire), &rx));
    ASSERT_EQ_INT(tx.state, rx.state);
    ASSERT_EQ_INT(tx.mode, rx.mode);
    ASSERT_EQ_INT(tx.angle_or_setpoint, rx.angle_or_setpoint);
    ASSERT_EQ_INT(tx.pos_x_or_test_ctrl, rx.pos_x_or_test_ctrl);
    ASSERT_EQ_INT(tx.pos_y, rx.pos_y);
    for (int i = 0; i < 4; ++i) {
        ASSERT_EQ_INT(tx.path[i], rx.path[i]);
    }

    /* Single-bit corruption must be rejected by CRC-8 */
    wire[7] ^= 0x04U;
    ASSERT_EQ_INT(CELLUVEYOR_ERR_CRC, celluveyor_uart_decode(wire, sizeof(wire), &rx));
    return 0;
}

static int test_uart_streaming_parser_resync(void)
{
    const UartCommandFrame tx = {
        .state              = CELLUVEYOR_STATE_RUNNING,
        .mode               = CELLUVEYOR_MODE_MANUAL,
        .angle_or_setpoint  = 120,
        .pos_x_or_test_ctrl = 0,
        .pos_y              = 2,
        .path               = { 2, 5, 8, -1 },
        .reserved           = 0
    };

    uint8_t valid[CELLUVEYOR_UART_FRAME_SIZE];
    ASSERT_EQ_INT(CELLUVEYOR_OK, celluveyor_uart_encode(&tx, valid, sizeof(valid)));

    /* Prefix with noise including a fake SOF [0xAA, 0x55] followed by valid frame */
    uint8_t stream[5 + CELLUVEYOR_UART_FRAME_SIZE];
    stream[0] = 0x13;
    stream[1] = 0xAA;
    stream[2] = 0x55;
    stream[3] = 0xFF;
    stream[4] = 0xAA;
    (void)memcpy(&stream[5], valid, sizeof(valid));

    UartFrameParser parser;
    celluveyor_uart_parser_init(&parser);

    UartCommandFrame decoded;
    bool got_frame = false;
    for (size_t i = 0U; i < sizeof(stream); ++i) {
        if (celluveyor_uart_parser_feed(&parser, stream[i], &decoded)) {
            got_frame = true;
        }
    }

    ASSERT_TRUE(got_frame);
    ASSERT_EQ_INT(1, parser.valid_frames);
    ASSERT_EQ_INT(1, parser.crc_errors);
    ASSERT_EQ_INT(120, decoded.angle_or_setpoint);
    ASSERT_EQ_INT(8, decoded.path[2]);
    ASSERT_EQ_INT(-1, decoded.path[3]);
    return 0;
}

/* -------------------------------------------------------------------------- */
/* 2. CAN Protocol Big-Endian Codec Tests                                     */
/* -------------------------------------------------------------------------- */

static int test_can_motion_signed_roundtrip(void)
{
    const CanMotionCommand tx = {
        .node_id      = 7,
        .rotation_deg = -90,
        .heading_deg  = -120,
        .velocity_rpm = -150
    };

    CanMessage msg;
    ASSERT_EQ_INT(CELLUVEYOR_OK, celluveyor_can_pack_motion_cmd(&tx, &msg));
    ASSERT_EQ_INT(CELLUVEYOR_CAN_ID_MOTION_CMD, msg.std_id);
    ASSERT_EQ_INT(7, msg.dlc);

    CanMotionCommand rx;
    ASSERT_EQ_INT(CELLUVEYOR_OK, celluveyor_can_unpack_motion_cmd(&msg, &rx));
    ASSERT_EQ_INT(7, rx.node_id);
    ASSERT_EQ_INT(-90, rx.rotation_deg);
    ASSERT_EQ_INT(-120, rx.heading_deg);
    ASSERT_EQ_INT(-150, rx.velocity_rpm);
    return 0;
}

/* -------------------------------------------------------------------------- */
/* 3. Hexagonal Grid Topology & Corridor Planner Tests                        */
/* -------------------------------------------------------------------------- */

static int test_hex_grid_six_directions(void)
{
    int16_t h = 0;
    const HexCoord c7 = { 2, 2 }; /* Center cell [7] has all 6 neighbors */

    ASSERT_EQ_INT(CELLUVEYOR_OK, hex_grid_compute_heading(c7, (HexCoord){ 2, 4 }, &h));
    ASSERT_EQ_INT(0, h);
    ASSERT_EQ_INT(CELLUVEYOR_OK, hex_grid_compute_heading(c7, (HexCoord){ 3, 3 }, &h));
    ASSERT_EQ_INT(60, h);
    ASSERT_EQ_INT(CELLUVEYOR_OK, hex_grid_compute_heading(c7, (HexCoord){ 3, 1 }, &h));
    ASSERT_EQ_INT(120, h);
    ASSERT_EQ_INT(CELLUVEYOR_OK, hex_grid_compute_heading(c7, (HexCoord){ 2, 0 }, &h));
    ASSERT_EQ_INT(180, h);
    ASSERT_EQ_INT(CELLUVEYOR_OK, hex_grid_compute_heading(c7, (HexCoord){ 1, 3 }, &h));
    ASSERT_EQ_INT(-60, h);
    ASSERT_EQ_INT(CELLUVEYOR_OK, hex_grid_compute_heading(c7, (HexCoord){ 1, 1 }, &h));
    ASSERT_EQ_INT(-120, h);
    return 0;
}

static int test_hex_grid_motion_plan_corridor(void)
{
    /* Path: [1](0,0) -> [4](1,1) -> [7](2,2) -> [9](3,1) */
    const int8_t path[4] = { 1, 4, 7, 9 };
    HexMotionPlan plan;

    ASSERT_EQ_INT(CELLUVEYOR_OK, hex_grid_build_motion_plan(path, 150, 65, &plan));
    ASSERT_EQ_INT(4, plan.path_length);
    ASSERT_EQ_INT(9, plan.destination_cell_id);
    ASSERT_EQ_INT(3, plan.destination_coord.x);
    ASSERT_EQ_INT(1, plan.destination_coord.y);

    /* Primary path headings & speeds */
    ASSERT_TRUE(plan.cells[1].active);
    ASSERT_EQ_INT(60, plan.cells[1].heading_deg);
    ASSERT_EQ_INT(150, plan.cells[1].velocity_rpm);

    ASSERT_TRUE(plan.cells[4].active);
    ASSERT_EQ_INT(60, plan.cells[4].heading_deg);
    ASSERT_EQ_INT(150, plan.cells[4].velocity_rpm);

    ASSERT_TRUE(plan.cells[7].active);
    ASSERT_EQ_INT(120, plan.cells[7].heading_deg);
    ASSERT_EQ_INT(150, plan.cells[7].velocity_rpm);

    /* Destination cell [9] uses approach speed 65 RPM along final heading 120 deg */
    ASSERT_TRUE(plan.cells[9].active);
    ASSERT_EQ_INT(120, plan.cells[9].heading_deg);
    ASSERT_EQ_INT(65, plan.cells[9].velocity_rpm);

    /* Corridor neighbor [10](3,3) is east of [9](3,1) -> must push west (180 deg) */
    ASSERT_TRUE(plan.cells[10].active);
    ASSERT_EQ_INT(180, plan.cells[10].heading_deg);

    /* Far corner [3](0,4) is not adjacent to waypoints [4,7,9] -> inactive */
    ASSERT_TRUE(!plan.cells[3].active);
    return 0;
}

/* -------------------------------------------------------------------------- */
/* 4. 3-Wheel Omni Kinematics & Discrete PID Tests                            */
/* -------------------------------------------------------------------------- */

static int test_omni_kinematics_zero_net_torque_invariant(void)
{
    for (int deg = -180; deg <= 180; deg += 15) {
        float w[3];
        omni_compute_translation_rpm((float)deg, 150.0f, w);
        /* For pure planar translation, sum of the 3 symmetric 120-deg wheel speeds is 0 */
        ASSERT_NEAR(0.0, w[0] + w[1] + w[2], 1e-3);
    }

    /* At 0 deg (East): V0 = 0, V1 = +150*sqrt(3)/2, V2 = -150*sqrt(3)/2 */
    float w0[3];
    omni_compute_translation_rpm(0.0f, 150.0f, w0);
    ASSERT_NEAR(0.0, w0[0], 1e-4);
    ASSERT_NEAR(129.9038, w0[1], 1e-3);
    ASSERT_NEAR(-129.9038, w0[2], 1e-3);

    /* Package-to-wheel rotation scaling ratio (70/29) */
    ASSERT_NEAR(217.2414, omni_package_deg_to_wheel_deg(90.0f, 70.0f, 29.0f), 1e-3);
    return 0;
}

static int test_pid_controller_clamping_and_reset(void)
{
    const PidConfig cfg = {
        .kp           = 0.5f,
        .ki           = 2.0f,
        .kd           = 0.05f,
        .out_min      = -1.0f,
        .out_max      =  1.0f,
        .integral_min = -0.4f,
        .integral_max =  0.4f
    };

    PidController pid;
    pid_init(&pid, &cfg);

    /* Large step error saturates output to +1.0 without derivative kick on first sample */
    const float out1 = pid_update(&pid, 100.0f, 0.0f, 0.01f);
    ASSERT_NEAR(1.0, out1, 1e-5);
    ASSERT_NEAR(0.4, pid.integral, 1e-5);

    /* Reset must clear accumulated integral and derivative state cleanly */
    pid_reset(&pid);
    ASSERT_NEAR(0.0, pid.integral, 1e-6);
    ASSERT_TRUE(!pid.initialized);
    return 0;
}

/* -------------------------------------------------------------------------- */
/* 5. Master & Slave Non-Blocking FSM Integration Tests                       */
/* -------------------------------------------------------------------------- */

typedef struct {
    CanMessage sent[64];
    size_t     sent_count;
} MockCanBus;

static CelluveyorStatus mock_master_send(const CanMessage *msg, void *ctx)
{
    MockCanBus *bus = (MockCanBus *)ctx;
    if (bus->sent_count < 64U) {
        bus->sent[bus->sent_count++] = *msg;
    }
    return CELLUVEYOR_OK;
}

static int test_master_fsm_registration_and_timeout_fault(void)
{
    MockCanBus bus;
    (void)memset(&bus, 0, sizeof(bus));

    MasterController master;
    master_controller_init(&master, mock_master_send, &bus);
    ASSERT_EQ_INT(MASTER_FSM_REGISTERING, master.fsm_state);

    /* Acknowledge nodes 1..10 cleanly */
    uint32_t t = 0U;
    for (uint8_t id = 1U; id <= 10U; ++id) {
        master_controller_tick(&master, t);
        ASSERT_EQ_INT(CELLUVEYOR_CAN_ID_REGISTER_REQ, bus.sent[bus.sent_count - 1U].std_id);
        ASSERT_EQ_INT(id, bus.sent[bus.sent_count - 1U].data[0]);

        CanMessage ack;
        (void)celluveyor_can_pack_register_ack(id, &ack);
        master_controller_on_can_rx(&master, &ack);
        t += 5U;
    }

    ASSERT_EQ_INT(MASTER_FSM_IDLE, master.fsm_state);
    ASSERT_TRUE(master_controller_is_ready(&master));

    /* Now simulate a fresh Master where Slave #1 never replies -> must fault instead of hanging */
    (void)memset(&bus, 0, sizeof(bus));
    master_controller_init(&master, mock_master_send, &bus);
    t = 0U;
    for (int step = 0; step < 10; ++step) {
        master_controller_tick(&master, t);
        t += MASTER_CAN_ACK_TIMEOUT_MS + 1U;
    }
    ASSERT_EQ_INT(MASTER_FSM_FAULT, master.fsm_state);
    ASSERT_EQ_INT(1, master.fault_node_id);
    return 0;
}

typedef struct {
    MockCanBus bus;
    float      duties[3];
    bool       stopped;
    int16_t    enc_deltas[3];
} MockSlaveHw;

static CelluveyorStatus mock_slave_can_send(const CanMessage *msg, void *ctx)
{
    MockSlaveHw *hw = (MockSlaveHw *)ctx;
    return mock_master_send(msg, &hw->bus);
}

static void mock_slave_set_duty(uint8_t idx, float duty, void *ctx)
{
    MockSlaveHw *hw = (MockSlaveHw *)ctx;
    hw->duties[idx] = duty;
    hw->stopped     = false;
}

static void mock_slave_stop_all(void *ctx)
{
    MockSlaveHw *hw = (MockSlaveHw *)ctx;
    hw->duties[0] = hw->duties[1] = hw->duties[2] = 0.0f;
    hw->stopped   = true;
}

static int16_t mock_slave_read_enc(uint8_t idx, void *ctx)
{
    MockSlaveHw *hw = (MockSlaveHw *)ctx;
    return hw->enc_deltas[idx];
}

static int test_slave_deferred_ack_and_reverse_velocity(void)
{
    MockSlaveHw hw;
    (void)memset(&hw, 0, sizeof(hw));

    const SlaveHardwareOps ops = {
        .can_send           = mock_slave_can_send,
        .set_motor_duty     = mock_slave_set_duty,
        .stop_all_motors    = mock_slave_stop_all,
        .read_encoder_delta = mock_slave_read_enc,
        .user_ctx           = &hw
    };

    SlaveController slave;
    slave_controller_init(&slave, 3U, &ops);

    /* Receiving register ping MUST NOT send CAN immediately (deferred ACK!) */
    CanMessage reg_req;
    (void)celluveyor_can_pack_register_req(3U, &reg_req);
    slave_controller_on_can_rx(&slave, &reg_req);
    ASSERT_EQ_INT(0, hw.bus.sent_count);
    ASSERT_EQ_INT(1, slave.ack_count);

    /* Main-loop tick flushes deferred ACK */
    slave_controller_tick(&slave, 0U);
    ASSERT_EQ_INT(1, hw.bus.sent_count);
    ASSERT_EQ_INT(CELLUVEYOR_CAN_ID_REGISTER_ACK, hw.bus.sent[0].std_id);
    ASSERT_EQ_INT(3, hw.bus.sent[0].data[0]);

    /* Enter TEST mode with negative velocity (-85 RPM) -> must command NEGATIVE duty on all 3 wheels */
    CanMessage st_msg;
    const CanStateCommand st_cmd = { 3U, CELLUVEYOR_STATE_RUNNING, CELLUVEYOR_MODE_TEST };
    (void)celluveyor_can_pack_state_cmd(&st_cmd, &st_msg);
    slave_controller_on_can_rx(&slave, &st_msg);

    CanMessage mot_msg;
    const CanMotionCommand mot_cmd = { 3U, 0, 0, -85 };
    (void)celluveyor_can_pack_motion_cmd(&mot_cmd, &mot_msg);
    slave_controller_on_can_rx(&slave, &mot_msg);

    slave_controller_tick(&slave, SLAVE_CONTROL_PERIOD_MS);
    ASSERT_TRUE(hw.duties[0] < -0.4f);
    ASSERT_TRUE(hw.duties[1] < -0.4f);
    ASSERT_TRUE(hw.duties[2] < -0.4f);
    return 0;
}

int main(void)
{
    printf("=== CELLUVEYOR Firmware Host Unit Test Suite ===\n");
    RUN_TEST(test_crc8_standard_check_vector);
    RUN_TEST(test_uart_encode_decode_roundtrip);
    RUN_TEST(test_uart_streaming_parser_resync);
    RUN_TEST(test_can_motion_signed_roundtrip);
    RUN_TEST(test_hex_grid_six_directions);
    RUN_TEST(test_hex_grid_motion_plan_corridor);
    RUN_TEST(test_omni_kinematics_zero_net_torque_invariant);
    RUN_TEST(test_pid_controller_clamping_and_reset);
    RUN_TEST(test_master_fsm_registration_and_timeout_fault);
    RUN_TEST(test_slave_deferred_ack_and_reverse_velocity);

    printf("\nSummary: %d/%d tests passed.\n", g_tests_run - g_tests_failed, g_tests_run);
    return (g_tests_failed == 0) ? 0 : 1;
}

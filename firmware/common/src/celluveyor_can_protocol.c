/**
 * @file celluveyor_can_protocol.c
 * @brief Big-Endian CAN 2.0A frame packing and unpacking implementation.
 */

#include "celluveyor_can_protocol.h"
#include <string.h>

static void write_i16_be(uint8_t *dst, int16_t value)
{
    const uint16_t raw = (uint16_t)value;
    dst[0] = (uint8_t)((raw >> 8U) & 0xFFU);
    dst[1] = (uint8_t)(raw & 0xFFU);
}

static int16_t read_i16_be(const uint8_t *src)
{
    const uint16_t raw = (uint16_t)(((uint16_t)src[0] << 8U) | (uint16_t)src[1]);
    return (int16_t)raw;
}

static CelluveyorStatus pack_single_node_msg(uint16_t std_id, uint8_t node_id, CanMessage *out_msg)
{
    if (out_msg == NULL) {
        return CELLUVEYOR_ERR_NULL_PTR;
    }
    if (!celluveyor_is_valid_cell_id((int32_t)node_id)) {
        return CELLUVEYOR_ERR_INVALID_ARG;
    }

    (void)memset(out_msg, 0, sizeof(*out_msg));
    out_msg->std_id  = std_id;
    out_msg->dlc     = CELLUVEYOR_CAN_DLC_REGISTER;
    out_msg->data[0] = node_id;
    return CELLUVEYOR_OK;
}

CelluveyorStatus celluveyor_can_pack_register_req(uint8_t node_id, CanMessage *out_msg)
{
    return pack_single_node_msg(CELLUVEYOR_CAN_ID_REGISTER_REQ, node_id, out_msg);
}

CelluveyorStatus celluveyor_can_pack_register_ack(uint8_t node_id, CanMessage *out_msg)
{
    return pack_single_node_msg(CELLUVEYOR_CAN_ID_REGISTER_ACK, node_id, out_msg);
}

CelluveyorStatus celluveyor_can_pack_cmd_ack(uint8_t node_id, CanMessage *out_msg)
{
    return pack_single_node_msg(CELLUVEYOR_CAN_ID_CMD_ACK, node_id, out_msg);
}

CelluveyorStatus celluveyor_can_pack_state_cmd(const CanStateCommand *cmd, CanMessage *out_msg)
{
    if ((cmd == NULL) || (out_msg == NULL)) {
        return CELLUVEYOR_ERR_NULL_PTR;
    }
    if (!celluveyor_is_valid_cell_id((int32_t)cmd->node_id)) {
        return CELLUVEYOR_ERR_INVALID_ARG;
    }

    (void)memset(out_msg, 0, sizeof(*out_msg));
    out_msg->std_id  = CELLUVEYOR_CAN_ID_STATE_CMD;
    out_msg->dlc     = CELLUVEYOR_CAN_DLC_STATE;
    out_msg->data[0] = cmd->node_id;
    out_msg->data[1] = cmd->state;
    out_msg->data[2] = cmd->mode;
    return CELLUVEYOR_OK;
}

CelluveyorStatus celluveyor_can_pack_motion_cmd(const CanMotionCommand *cmd, CanMessage *out_msg)
{
    if ((cmd == NULL) || (out_msg == NULL)) {
        return CELLUVEYOR_ERR_NULL_PTR;
    }
    if (!celluveyor_is_valid_cell_id((int32_t)cmd->node_id)) {
        return CELLUVEYOR_ERR_INVALID_ARG;
    }

    (void)memset(out_msg, 0, sizeof(*out_msg));
    out_msg->std_id  = CELLUVEYOR_CAN_ID_MOTION_CMD;
    out_msg->dlc     = CELLUVEYOR_CAN_DLC_MOTION;
    out_msg->data[0] = cmd->node_id;
    write_i16_be(&out_msg->data[1], cmd->rotation_deg);
    write_i16_be(&out_msg->data[3], cmd->heading_deg);
    write_i16_be(&out_msg->data[5], cmd->velocity_rpm);
    return CELLUVEYOR_OK;
}

CelluveyorStatus celluveyor_can_unpack_node_id(const CanMessage *msg, uint8_t *out_node_id)
{
    if ((msg == NULL) || (out_node_id == NULL)) {
        return CELLUVEYOR_ERR_NULL_PTR;
    }
    if (msg->dlc < CELLUVEYOR_CAN_DLC_ACK) {
        return CELLUVEYOR_ERR_FRAME;
    }
    if (!celluveyor_is_valid_cell_id((int32_t)msg->data[0])) {
        return CELLUVEYOR_ERR_INVALID_ARG;
    }

    *out_node_id = msg->data[0];
    return CELLUVEYOR_OK;
}

CelluveyorStatus celluveyor_can_unpack_state_cmd(const CanMessage *msg, CanStateCommand *out_cmd)
{
    if ((msg == NULL) || (out_cmd == NULL)) {
        return CELLUVEYOR_ERR_NULL_PTR;
    }
    if ((msg->std_id != CELLUVEYOR_CAN_ID_STATE_CMD) || (msg->dlc < CELLUVEYOR_CAN_DLC_STATE)) {
        return CELLUVEYOR_ERR_FRAME;
    }
    if (!celluveyor_is_valid_cell_id((int32_t)msg->data[0])) {
        return CELLUVEYOR_ERR_INVALID_ARG;
    }

    out_cmd->node_id = msg->data[0];
    out_cmd->state   = msg->data[1];
    out_cmd->mode    = msg->data[2];
    return CELLUVEYOR_OK;
}

CelluveyorStatus celluveyor_can_unpack_motion_cmd(const CanMessage *msg, CanMotionCommand *out_cmd)
{
    if ((msg == NULL) || (out_cmd == NULL)) {
        return CELLUVEYOR_ERR_NULL_PTR;
    }
    if ((msg->std_id != CELLUVEYOR_CAN_ID_MOTION_CMD) || (msg->dlc < CELLUVEYOR_CAN_DLC_MOTION)) {
        return CELLUVEYOR_ERR_FRAME;
    }
    if (!celluveyor_is_valid_cell_id((int32_t)msg->data[0])) {
        return CELLUVEYOR_ERR_INVALID_ARG;
    }

    out_cmd->node_id      = msg->data[0];
    out_cmd->rotation_deg = read_i16_be(&msg->data[1]);
    out_cmd->heading_deg  = read_i16_be(&msg->data[3]);
    out_cmd->velocity_rpm = read_i16_be(&msg->data[5]);
    return CELLUVEYOR_OK;
}

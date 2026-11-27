/**
 * @file celluveyor_can_protocol.h
 * @brief Shared CAN 2.0A (11-bit Standard ID, 500 kbps) protocol definitions and codec.
 *
 * Multi-byte integers in CAN payloads use Big-Endian (network byte order).
 */

#ifndef CELLUVEYOR_CAN_PROTOCOL_H
#define CELLUVEYOR_CAN_PROTOCOL_H

#include "celluveyor_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/** CAN Standard IDs (11-bit). */
#define CELLUVEYOR_CAN_ID_REGISTER_REQ  ((uint16_t)0x501U) /**< Master -> Slave: Registration ping (DLC=1) */
#define CELLUVEYOR_CAN_ID_REGISTER_ACK  ((uint16_t)0x502U) /**< Slave -> Master: Registration ack  (DLC=1) */
#define CELLUVEYOR_CAN_ID_MOTION_CMD    ((uint16_t)0x503U) /**< Master -> Slave: Motion command    (DLC=7) */
#define CELLUVEYOR_CAN_ID_STATE_CMD     ((uint16_t)0x504U) /**< Master -> Slave: State/Mode update (DLC=3) */
#define CELLUVEYOR_CAN_ID_CMD_ACK       ((uint16_t)0x505U) /**< Slave -> Master: Command ack       (DLC=1) */

/** Payload lengths (DLC). */
#define CELLUVEYOR_CAN_DLC_REGISTER     (1U)
#define CELLUVEYOR_CAN_DLC_STATE        (3U)
#define CELLUVEYOR_CAN_DLC_MOTION       (7U)
#define CELLUVEYOR_CAN_DLC_ACK          (1U)

/**
 * @brief Generic hardware-independent CAN 2.0A frame container.
 */
typedef struct {
    uint16_t std_id;
    uint8_t  dlc;
    uint8_t  data[8];
} CanMessage;

/**
 * @brief Decoded state/mode control command (CAN ID 0x504).
 */
typedef struct {
    uint8_t node_id;
    uint8_t state;
    uint8_t mode;
} CanStateCommand;

/**
 * @brief Decoded motion control command (CAN ID 0x503).
 *
 * Note: All motion fields are signed 16-bit integers to properly support
 * negative angles, headings, and reverse velocities in TEST mode.
 */
typedef struct {
    uint8_t node_id;
    int16_t rotation_deg;    /**< In-place package rotation target [deg]. */
    int16_t heading_deg;     /**< Translation vector heading [-180..180 deg]. */
    int16_t velocity_rpm;    /**< Target translation or wheel speed [RPM] (signed). */
} CanMotionCommand;

CelluveyorStatus celluveyor_can_pack_register_req(uint8_t node_id, CanMessage *out_msg);
CelluveyorStatus celluveyor_can_pack_register_ack(uint8_t node_id, CanMessage *out_msg);
CelluveyorStatus celluveyor_can_pack_cmd_ack(uint8_t node_id, CanMessage *out_msg);
CelluveyorStatus celluveyor_can_pack_state_cmd(const CanStateCommand *cmd, CanMessage *out_msg);
CelluveyorStatus celluveyor_can_pack_motion_cmd(const CanMotionCommand *cmd, CanMessage *out_msg);

CelluveyorStatus celluveyor_can_unpack_node_id(const CanMessage *msg, uint8_t *out_node_id);
CelluveyorStatus celluveyor_can_unpack_state_cmd(const CanMessage *msg, CanStateCommand *out_cmd);
CelluveyorStatus celluveyor_can_unpack_motion_cmd(const CanMessage *msg, CanMotionCommand *out_cmd);

#ifdef __cplusplus
}
#endif

#endif /* CELLUVEYOR_CAN_PROTOCOL_H */

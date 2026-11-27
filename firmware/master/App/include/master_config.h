/**
 * @file master_config.h
 * @brief Compile-time configuration parameters for the STM32 Master coordinator.
 */

#ifndef MASTER_CONFIG_H
#define MASTER_CONFIG_H

/** Default linear translation speed setpoint for active path and corridor cells [RPM]. */
#define MASTER_CRUISE_VELOCITY_RPM       (150)

/** Reduced deceleration speed setpoint on the final destination cell [RPM]. */
#define MASTER_APPROACH_VELOCITY_RPM     (65)

/** Timeout waiting for a single Slave CAN acknowledgement before retry [ms]. */
#define MASTER_CAN_ACK_TIMEOUT_MS        (25U)

/** Maximum retransmission attempts per CAN command before flagging a bus fault. */
#define MASTER_CAN_MAX_RETRIES           (5U)

/** Minimum interval between automatic re-registration attempts in FAULT state [ms]. */
#define MASTER_FAULT_RETRY_INTERVAL_MS   (2000U)

/** Enable in-place package orientation correction after reaching the destination cell (0/1). */
#define MASTER_ENABLE_ANGLE_ALIGNMENT    (0U)

/** Angular deadband around 90 degrees within which no rotation correction is commanded [deg]. */
#define MASTER_ANGLE_TARGET_DEG          (90)
#define MASTER_ANGLE_TOLERANCE_DEG       (15)

/** Capacity of the non-blocking CAN outbound command queue. */
#define MASTER_CAN_TX_QUEUE_CAPACITY     (32U)

/** Capacity of the ISR-to-main UART RX ring buffer (must be a power of 2). */
#define MASTER_UART_RX_RING_SIZE         (64U)

/** Capacity of the ISR-to-main CAN RX ring buffer (must be a power of 2). */
#define MASTER_CAN_RX_RING_SIZE          (16U)

#endif /* MASTER_CONFIG_H */

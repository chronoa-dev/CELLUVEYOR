/**
 * @file celluveyor_types.h
 * @brief Shared domain types, enumerations, and system constants for CELLUVEYOR firmware.
 *
 * This header is strictly hardware-independent (ISO C99) and shared across the
 * STM32 Master controller, STM32 Slave cell actuators, and host unit test suite.
 */

#ifndef CELLUVEYOR_TYPES_H
#define CELLUVEYOR_TYPES_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** Total number of hexagonal conveyor modules in the system (IDs 1..10). */
#define CELLUVEYOR_NUM_CELLS        (10U)

/** Maximum number of waypoints in a single path command (graph diameter + 1). */
#define CELLUVEYOR_MAX_PATH_LEN     (4U)

/** Number of omni-directional drive motors per hexagonal cell module. */
#define CELLUVEYOR_MOTORS_PER_CELL  (3U)

/** Sentinel value indicating an unused path slot or absent package. */
#define CELLUVEYOR_INVALID_CELL_ID  ((int8_t)-1)

/**
 * @brief High-level conveyor execution state commanded by the host PC.
 */
typedef enum {
    CELLUVEYOR_STATE_STOPPED = 0U, /**< All cells stopped; motors disabled/braked. */
    CELLUVEYOR_STATE_RUNNING = 1U  /**< Active execution in the selected operating mode. */
} CelluveyorState;

/**
 * @brief Conveyor operating mode selected on the host HMI.
 */
typedef enum {
    CELLUVEYOR_MODE_NONE   = 0U, /**< No mode selected. */
    CELLUVEYOR_MODE_AUTO   = 1U, /**< Vision + QR-based automated package sorting. */
    CELLUVEYOR_MODE_MANUAL = 2U, /**< Operator-selected source-to-destination routing. */
    CELLUVEYOR_MODE_TEST   = 3U  /**< Open/closed-loop diagnostic position & velocity test. */
} CelluveyorMode;

/**
 * @brief Sub-mode selector used exclusively when mode == CELLUVEYOR_MODE_TEST.
 */
typedef enum {
    CELLUVEYOR_TEST_NONE     = 0U, /**< No test active. */
    CELLUVEYOR_TEST_POSITION = 1U, /**< Rotate all cells in place by target degrees. */
    CELLUVEYOR_TEST_VELOCITY = 2U  /**< Drive all 3 motors at target signed RPM. */
} CelluveyorTestControl;

/**
 * @brief Generic return status codes for protocol and controller APIs.
 */
typedef enum {
    CELLUVEYOR_OK              = 0,  /**< Operation succeeded. */
    CELLUVEYOR_ERR_NULL_PTR    = -1, /**< Null pointer argument supplied. */
    CELLUVEYOR_ERR_INVALID_ARG = -2, /**< Parameter out of valid range. */
    CELLUVEYOR_ERR_BUFFER_SIZE = -3, /**< Supplied buffer is too small. */
    CELLUVEYOR_ERR_CRC         = -4, /**< Frame checksum verification failed. */
    CELLUVEYOR_ERR_FRAME       = -5, /**< Malformed header or framing error. */
    CELLUVEYOR_ERR_TIMEOUT     = -6, /**< Expected acknowledgement timed out. */
    CELLUVEYOR_ERR_BUS         = -7  /**< Underlying transport transmit/receive error. */
} CelluveyorStatus;

/**
 * @brief Validates that a 1-based cell node ID lies within [1, CELLUVEYOR_NUM_CELLS].
 */
static inline bool celluveyor_is_valid_cell_id(int32_t cell_id)
{
    return (cell_id >= 1) && (cell_id <= (int32_t)CELLUVEYOR_NUM_CELLS);
}

#ifdef __cplusplus
}
#endif

#endif /* CELLUVEYOR_TYPES_H */

/**
 * @file celluveyor_uart_protocol.h
 * @brief Framed binary UART protocol (SOF + Payload + CRC-8/SMBUS) between PC Host and Master MCU.
 *
 * Wire Frame Layout (16 bytes total, Little-Endian for multi-byte integers):
 *   Byte  0    : SOF0 (0xAA)
 *   Byte  1    : SOF1 (0x55)
 *   Byte  2    : state (uint8_t: CelluveyorState)
 *   Byte  3    : mode  (uint8_t: CelluveyorMode)
 *   Byte  4..5 : angle_or_setpoint (int16_t LE: box angle [deg] or TEST target [deg/RPM])
 *   Byte  6..7 : pos_x_or_test_ctrl (int16_t LE: current grid X, or CelluveyorTestControl in TEST)
 *   Byte  8..9 : pos_y (int16_t LE: current grid Y, -1 if no box detected)
 *   Byte 10..13: path[4] (int8_t[4]: 1-based cell IDs [1..10], -1 for unused slots)
 *   Byte 14    : reserved (uint8_t: 0x00, reserved for future sequence/flags)
 *   Byte 15    : crc8 (CRC-8/SMBUS poly=0x07, init=0x00 over bytes 2..14)
 */

#ifndef CELLUVEYOR_UART_PROTOCOL_H
#define CELLUVEYOR_UART_PROTOCOL_H

#include "celluveyor_types.h"

#ifdef __cplusplus
extern "C" {
#endif

#define CELLUVEYOR_UART_SOF0         ((uint8_t)0xAAU)
#define CELLUVEYOR_UART_SOF1         ((uint8_t)0x55U)
#define CELLUVEYOR_UART_PAYLOAD_SIZE (13U)
#define CELLUVEYOR_UART_FRAME_SIZE   (16U)

/**
 * @brief Decoded PC-to-Master command payload.
 */
typedef struct {
    uint8_t state;
    uint8_t mode;
    int16_t angle_or_setpoint;
    int16_t pos_x_or_test_ctrl;
    int16_t pos_y;
    int8_t  path[CELLUVEYOR_MAX_PATH_LEN];
    uint8_t reserved;
} UartCommandFrame;

/**
 * @brief Stateful byte-stream parser with automatic start-of-frame resynchronization.
 */
typedef struct {
    uint8_t  buffer[CELLUVEYOR_UART_FRAME_SIZE];
    uint8_t  index;
    uint32_t valid_frames;
    uint32_t crc_errors;
} UartFrameParser;

/**
 * @brief Computes CRC-8/SMBUS (polynomial 0x07, init 0x00, MSB-first, no reflection).
 *
 * Standard check vector: crc8_smbus("123456789", 9) == 0xF4.
 *
 * @param data Pointer to input byte buffer.
 * @param length Number of bytes to process.
 * @return Computed 8-bit CRC value.
 */
uint8_t celluveyor_crc8_smbus(const uint8_t *data, size_t length);

/**
 * @brief Encodes a command structure into a 16-byte UART wire frame with SOF and CRC-8.
 *
 * @param cmd Pointer to source command structure.
 * @param out_buf Destination buffer of at least CELLUVEYOR_UART_FRAME_SIZE bytes.
 * @param out_buf_size Capacity of out_buf in bytes.
 * @return CELLUVEYOR_OK on success, or an error code.
 */
CelluveyorStatus celluveyor_uart_encode(const UartCommandFrame *cmd,
                                        uint8_t *out_buf,
                                        size_t out_buf_size);

/**
 * @brief Decodes and validates a complete 16-byte UART wire frame.
 *
 * @param in_buf Input buffer containing CELLUVEYOR_UART_FRAME_SIZE bytes.
 * @param in_len Length of input buffer.
 * @param out_cmd Destination structure for decoded fields.
 * @return CELLUVEYOR_OK if SOF and CRC match; CELLUVEYOR_ERR_FRAME or CELLUVEYOR_ERR_CRC otherwise.
 */
CelluveyorStatus celluveyor_uart_decode(const uint8_t *in_buf,
                                        size_t in_len,
                                        UartCommandFrame *out_cmd);

/**
 * @brief Resets a streaming UART frame parser to its initial state.
 *
 * @param parser Parser instance to initialize.
 */
void celluveyor_uart_parser_init(UartFrameParser *parser);

/**
 * @brief Feeds a single incoming UART byte into the streaming parser.
 *
 * If a valid frame completes, populates @p out_cmd and returns true.
 * If CRC validation fails, increments crc_errors and automatically resynchronizes
 * on any embedded SOF sequence inside the buffered bytes.
 *
 * @param parser Active parser instance.
 * @param byte Next received byte from UART RX.
 * @param out_cmd Destination structure populated only when returning true.
 * @return true if a valid complete frame was decoded; false otherwise.
 */
bool celluveyor_uart_parser_feed(UartFrameParser *parser,
                                 uint8_t byte,
                                 UartCommandFrame *out_cmd);

#ifdef __cplusplus
}
#endif

#endif /* CELLUVEYOR_UART_PROTOCOL_H */

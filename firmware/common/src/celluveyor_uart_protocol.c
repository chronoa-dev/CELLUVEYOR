/**
 * @file celluveyor_uart_protocol.c
 * @brief Implementation of CRC-8/SMBUS and framed binary UART codec/streaming parser.
 */

#include "celluveyor_uart_protocol.h"
#include <string.h>

static uint16_t read_u16_le(const uint8_t *buf)
{
    return (uint16_t)((uint16_t)buf[0] | ((uint16_t)buf[1] << 8U));
}

static void write_u16_le(uint8_t *buf, uint16_t value)
{
    buf[0] = (uint8_t)(value & 0xFFU);
    buf[1] = (uint8_t)((value >> 8U) & 0xFFU);
}

uint8_t celluveyor_crc8_smbus(const uint8_t *data, size_t length)
{
    uint8_t crc = 0x00U;
    if (data == NULL) {
        return 0x00U;
    }

    for (size_t i = 0U; i < length; ++i) {
        crc ^= data[i];
        for (uint8_t bit = 0U; bit < 8U; ++bit) {
            if ((crc & 0x80U) != 0U) {
                crc = (uint8_t)((crc << 1U) ^ 0x07U);
            } else {
                crc = (uint8_t)(crc << 1U);
            }
        }
    }
    return crc;
}

CelluveyorStatus celluveyor_uart_encode(const UartCommandFrame *cmd,
                                        uint8_t *out_buf,
                                        size_t out_buf_size)
{
    if ((cmd == NULL) || (out_buf == NULL)) {
        return CELLUVEYOR_ERR_NULL_PTR;
    }
    if (out_buf_size < CELLUVEYOR_UART_FRAME_SIZE) {
        return CELLUVEYOR_ERR_BUFFER_SIZE;
    }

    out_buf[0] = CELLUVEYOR_UART_SOF0;
    out_buf[1] = CELLUVEYOR_UART_SOF1;
    out_buf[2] = cmd->state;
    out_buf[3] = cmd->mode;
    write_u16_le(&out_buf[4], (uint16_t)cmd->angle_or_setpoint);
    write_u16_le(&out_buf[6], (uint16_t)cmd->pos_x_or_test_ctrl);
    write_u16_le(&out_buf[8], (uint16_t)cmd->pos_y);

    for (size_t i = 0U; i < CELLUVEYOR_MAX_PATH_LEN; ++i) {
        out_buf[10U + i] = (uint8_t)cmd->path[i];
    }

    out_buf[14] = cmd->reserved;
    out_buf[15] = celluveyor_crc8_smbus(&out_buf[2], CELLUVEYOR_UART_PAYLOAD_SIZE);

    return CELLUVEYOR_OK;
}

CelluveyorStatus celluveyor_uart_decode(const uint8_t *in_buf,
                                        size_t in_len,
                                        UartCommandFrame *out_cmd)
{
    if ((in_buf == NULL) || (out_cmd == NULL)) {
        return CELLUVEYOR_ERR_NULL_PTR;
    }
    if (in_len < CELLUVEYOR_UART_FRAME_SIZE) {
        return CELLUVEYOR_ERR_BUFFER_SIZE;
    }
    if ((in_buf[0] != CELLUVEYOR_UART_SOF0) || (in_buf[1] != CELLUVEYOR_UART_SOF1)) {
        return CELLUVEYOR_ERR_FRAME;
    }

    const uint8_t expected_crc = celluveyor_crc8_smbus(&in_buf[2], CELLUVEYOR_UART_PAYLOAD_SIZE);
    if (in_buf[15] != expected_crc) {
        return CELLUVEYOR_ERR_CRC;
    }

    out_cmd->state              = in_buf[2];
    out_cmd->mode               = in_buf[3];
    out_cmd->angle_or_setpoint  = (int16_t)read_u16_le(&in_buf[4]);
    out_cmd->pos_x_or_test_ctrl = (int16_t)read_u16_le(&in_buf[6]);
    out_cmd->pos_y              = (int16_t)read_u16_le(&in_buf[8]);

    for (size_t i = 0U; i < CELLUVEYOR_MAX_PATH_LEN; ++i) {
        out_cmd->path[i] = (int8_t)in_buf[10U + i];
    }

    out_cmd->reserved = in_buf[14];
    return CELLUVEYOR_OK;
}

void celluveyor_uart_parser_init(UartFrameParser *parser)
{
    if (parser == NULL) {
        return;
    }
    (void)memset(parser, 0, sizeof(*parser));
}

static void parser_resync_buffer(UartFrameParser *parser)
{
    /* Search bytes [1..FRAME_SIZE-1] for a potential nested SOF sequence */
    for (uint8_t shift = 1U; shift < CELLUVEYOR_UART_FRAME_SIZE; ++shift) {
        if (parser->buffer[shift] == CELLUVEYOR_UART_SOF0) {
            const uint8_t remaining = (uint8_t)(CELLUVEYOR_UART_FRAME_SIZE - shift);
            if ((remaining == 1U) || (parser->buffer[shift + 1U] == CELLUVEYOR_UART_SOF1)) {
                (void)memmove(&parser->buffer[0], &parser->buffer[shift], remaining);
                parser->index = remaining;
                return;
            }
        }
    }
    parser->index = 0U;
}

bool celluveyor_uart_parser_feed(UartFrameParser *parser,
                                 uint8_t byte,
                                 UartCommandFrame *out_cmd)
{
    if ((parser == NULL) || (out_cmd == NULL)) {
        return false;
    }

    if (parser->index == 0U) {
        if (byte == CELLUVEYOR_UART_SOF0) {
            parser->buffer[0] = byte;
            parser->index = 1U;
        }
        return false;
    }

    if (parser->index == 1U) {
        if (byte == CELLUVEYOR_UART_SOF1) {
            parser->buffer[1] = byte;
            parser->index = 2U;
        } else if (byte == CELLUVEYOR_UART_SOF0) {
            /* Repeated 0xAA could be the real start of [0xAA, 0x55] */
            parser->buffer[0] = byte;
            parser->index = 1U;
        } else {
            parser->index = 0U;
        }
        return false;
    }

    parser->buffer[parser->index++] = byte;

    if (parser->index < CELLUVEYOR_UART_FRAME_SIZE) {
        return false;
    }

    if (celluveyor_uart_decode(parser->buffer, CELLUVEYOR_UART_FRAME_SIZE, out_cmd) == CELLUVEYOR_OK) {
        parser->valid_frames++;
        parser->index = 0U;
        return true;
    }

    parser->crc_errors++;
    parser_resync_buffer(parser);
    return false;
}

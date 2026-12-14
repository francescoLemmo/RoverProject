/**
 * @file    uart_bridge.c
 * @brief   Implementation of the ICD v3.0 section 5 UART framing encoder and
 *          byte-oriented FSM parser (0xAA 0x55 | ID(2B LE) | LEN | PAYLOAD | CRC8_U).
 * @author  Team MiniRover (RTSA / EDC / AES)
 * @date    2026-12-14
 *
 * @note    Manually written module (not auto-generated).
 *
 * @copyright
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation; either version 2 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
 * GNU General Public License for more details.
 */

#include "uart_bridge.h"
#include "rover_crc8.h"

#include <string.h>

void uart_bridge_parser_init(uart_bridge_parser_t *parser)
{
    if (parser == NULL) {
        return;
    }
    memset(parser, 0, sizeof(*parser));
    parser->state = UART_FSM_WAIT_SOF0;
}

size_t uart_bridge_encode(uint16_t       can_id,
                          const uint8_t *payload,
                          uint8_t        payload_len,
                          uint8_t       *out_buf,
                          size_t         out_size)
{
    const size_t total_len = 6U + (size_t)payload_len;

    if ((out_buf == NULL) ||
        (can_id > UART_BRIDGE_MAX_STD_CAN_ID) ||
        (payload_len > UART_BRIDGE_MAX_PAYLOAD) ||
        ((payload_len > 0U) && (payload == NULL)) ||
        (out_size < total_len)) {
        return 0U;
    }

    out_buf[0] = UART_BRIDGE_SOF0;
    out_buf[1] = UART_BRIDGE_SOF1;
    out_buf[2] = (uint8_t)(can_id & 0xFFU);
    out_buf[3] = (uint8_t)((can_id >> 8U) & 0xFFU);
    out_buf[4] = payload_len;

    if (payload_len > 0U) {
        memcpy(&out_buf[5], payload, payload_len);
    }

    out_buf[5U + payload_len] = rover_crc8_uart_compute(can_id, payload, payload_len);
    return total_len;
}

uart_bridge_result_t uart_bridge_parser_feed(uart_bridge_parser_t *parser,
                                             uint8_t               byte,
                                             uart_bridge_frame_t  *out_frame)
{
    if ((parser == NULL) || (out_frame == NULL)) {
        return UART_BRIDGE_RES_INCOMPLETE;
    }

    switch (parser->state) {
        case UART_FSM_WAIT_SOF0:
            if (byte == UART_BRIDGE_SOF0) {
                parser->state = UART_FSM_WAIT_SOF1;
            }
            return UART_BRIDGE_RES_INCOMPLETE;

        case UART_FSM_WAIT_SOF1:
            if (byte == UART_BRIDGE_SOF1) {
                parser->state = UART_FSM_READ_ID_LO;
            } else if (byte != UART_BRIDGE_SOF0) {
                /* Stay in WAIT_SOF1 on repeated 0xAA to avoid missing back-to-back SOF */
                parser->state = UART_FSM_WAIT_SOF0;
            }
            return UART_BRIDGE_RES_INCOMPLETE;

        case UART_FSM_READ_ID_LO:
            parser->can_id = (uint16_t)byte;
            parser->state  = UART_FSM_READ_ID_HI;
            return UART_BRIDGE_RES_INCOMPLETE;

        case UART_FSM_READ_ID_HI:
            parser->can_id |= (uint16_t)((uint16_t)byte << 8U);
            if (parser->can_id > UART_BRIDGE_MAX_STD_CAN_ID) {
                parser->state = UART_FSM_WAIT_SOF0;
                return UART_BRIDGE_RES_ERR_ID;
            }
            parser->state = UART_FSM_READ_LEN;
            return UART_BRIDGE_RES_INCOMPLETE;

        case UART_FSM_READ_LEN:
            if (byte > UART_BRIDGE_MAX_PAYLOAD) {
                parser->state = UART_FSM_WAIT_SOF0;
                return UART_BRIDGE_RES_ERR_LEN;
            }
            parser->len   = byte;
            parser->idx   = 0U;
            parser->state = (byte == 0U) ? UART_FSM_READ_CRC : UART_FSM_READ_PAYLOAD;
            return UART_BRIDGE_RES_INCOMPLETE;

        case UART_FSM_READ_PAYLOAD:
            parser->payload[parser->idx++] = byte;
            if (parser->idx >= parser->len) {
                parser->state = UART_FSM_READ_CRC;
            }
            return UART_BRIDGE_RES_INCOMPLETE;

        case UART_FSM_READ_CRC: {
            const uint8_t expected_crc = rover_crc8_uart_compute(
                parser->can_id, parser->payload, parser->len);
            parser->state = UART_FSM_WAIT_SOF0;

            if (byte != expected_crc) {
                return UART_BRIDGE_RES_ERR_CRC;
            }

            out_frame->can_id = parser->can_id;
            out_frame->len    = parser->len;
            if (parser->len > 0U) {
                memcpy(out_frame->payload, parser->payload, parser->len);
            }
            return UART_BRIDGE_RES_FRAME_OK;
        }

        default:
            parser->state = UART_FSM_WAIT_SOF0;
            return UART_BRIDGE_RES_INCOMPLETE;
    }
}

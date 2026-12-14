/**
 * @file    uart_bridge.h
 * @brief   ICD v3.0 section 5 UART framing encoder and byte-oriented FSM parser
 *          for the ESP32 <-> STM32G071 bridge (max 14 bytes, end-to-end payload).
 * @author  Team MiniRover (RTSA / EDC / AES)
 * @date    2026-12-14
 *
 * @note    Manually written module (not auto-generated).
 *          Hardware-independent pure C: reusable identically on STM32G071.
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

#ifndef UART_BRIDGE_H
#define UART_BRIDGE_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stddef.h>

/* Wire format constants (ICD v3.0 section 5) */
#define UART_BRIDGE_SOF0           (0xAAU)
#define UART_BRIDGE_SOF1           (0x55U)
#define UART_BRIDGE_MAX_PAYLOAD    (8U)
#define UART_BRIDGE_MAX_FRAME_LEN  (14U) /* 2 SOF + 2 ID + 1 LEN + 8 DATA + 1 CRC8_U */
#define UART_BRIDGE_MAX_STD_CAN_ID (0x7FFU)

/**
 * @brief Decoded UART bridge frame (encapsulated CAN 2.0A frame).
 */
typedef struct {
    uint16_t can_id;                          /**< Standard 11-bit CAN ID (0x000..0x7FF) */
    uint8_t  len;                             /**< Payload length (0..8 bytes) */
    uint8_t  payload[UART_BRIDGE_MAX_PAYLOAD];/**< Raw CAN payload (inner CAN CRC untouched) */
} uart_bridge_frame_t;

/**
 * @brief Result returned by uart_bridge_parser_feed().
 */
typedef enum {
    UART_BRIDGE_RES_INCOMPLETE = 0, /**< Byte accepted, waiting for more bytes */
    UART_BRIDGE_RES_FRAME_OK   = 1, /**< Complete frame decoded with valid CRC8_U */
    UART_BRIDGE_RES_ERR_ID     = 2, /**< Invalid 11-bit CAN ID (> 0x7FF) */
    UART_BRIDGE_RES_ERR_LEN    = 3, /**< Invalid DLC (> 8) */
    UART_BRIDGE_RES_ERR_CRC    = 4  /**< CRC8_U mismatch */
} uart_bridge_result_t;

/**
 * @brief Internal FSM states for the byte-oriented UART parser.
 */
typedef enum {
    UART_FSM_WAIT_SOF0 = 0,
    UART_FSM_WAIT_SOF1,
    UART_FSM_READ_ID_LO,
    UART_FSM_READ_ID_HI,
    UART_FSM_READ_LEN,
    UART_FSM_READ_PAYLOAD,
    UART_FSM_READ_CRC
} uart_bridge_fsm_state_t;

/**
 * @brief Parser instance context (zero-allocation, reentrant).
 */
typedef struct {
    uart_bridge_fsm_state_t state;
    uint16_t                can_id;
    uint8_t                 len;
    uint8_t                 idx;
    uint8_t                 payload[UART_BRIDGE_MAX_PAYLOAD];
} uart_bridge_parser_t;

/**
 * @brief  Initialize or reset a UART bridge parser instance.
 * @param  parser Pointer to parser context.
 */
void uart_bridge_parser_init(uart_bridge_parser_t *parser);

/**
 * @brief  Encode a CAN frame into an ICD v3.0 UART packet with CRC8_U.
 *         Never modifies or recalculates the inner CAN CRC byte inside payload.
 * @param  can_id      Standard 11-bit CAN identifier (0x000..0x7FF).
 * @param  payload     Pointer to CAN payload bytes (may be NULL if payload_len == 0).
 * @param  payload_len Number of payload bytes (0..8).
 * @param  out_buf     Destination buffer (must hold at least 6 + payload_len bytes).
 * @param  out_size    Capacity of out_buf in bytes.
 * @retval Encoded packet length in bytes (6..14), or 0 on invalid parameters.
 */
size_t uart_bridge_encode(uint16_t       can_id,
                          const uint8_t *payload,
                          uint8_t        payload_len,
                          uint8_t       *out_buf,
                          size_t         out_size);

/**
 * @brief  Feed a single received UART byte into the byte-oriented FSM parser.
 * @param  parser    Pointer to parser context.
 * @param  byte      Incoming byte from UART RX.
 * @param  out_frame Populated only when returning UART_BRIDGE_RES_FRAME_OK.
 * @retval Parsing status (UART_BRIDGE_RES_*).
 */
uart_bridge_result_t uart_bridge_parser_feed(uart_bridge_parser_t *parser,
                                             uint8_t               byte,
                                             uart_bridge_frame_t  *out_frame);

#ifdef __cplusplus
}
#endif

#endif /* UART_BRIDGE_H */

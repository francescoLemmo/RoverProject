/**
 * @file    rover_crc8.h
 * @brief   End-to-end CRC-8 (poly 0x07) and cyclic sequence-counter helpers
 *          for the Mini Rover CAN 2.0A and UART protocols (ICD v3.0).
 * @author  Team MiniRover (RTSA / EDC / AES)
 * @date    2026-12-11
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

#ifndef ROVER_CRC8_H
#define ROVER_CRC8_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

/* Exported constants --------------------------------------------------------*/
#define ROVER_CRC8_POLY  (0x07U) /**< CRC-8 generator polynomial (x^8 + x^2 + x + 1) */
#define ROVER_CRC8_INIT  (0x00U) /**< Initial CRC-8 register value */

/* Exported functions --------------------------------------------------------*/

/**
 * @brief  Incrementally update a CRC-8 value over a byte buffer.
 * @param  crc  Current CRC-8 accumulator value (start with ROVER_CRC8_INIT).
 * @param  data Pointer to input byte buffer.
 * @param  len  Number of bytes to process.
 * @retval Updated CRC-8 value.
 */
uint8_t rover_crc8_update(uint8_t crc, const uint8_t *data, uint8_t len);

/**
 * @brief  Compute end-to-end CAN frame CRC-8 per ICD v3.0 section 4.2.
 *         Covers [id_lo, id_hi, payload[0 .. payload_len - 1]] in Little-Endian.
 * @param  can_id      Standard 11-bit CAN identifier (stored as uint16_t).
 * @param  payload     Pointer to CAN payload bytes (excluding trailing CRC byte).
 * @param  payload_len Number of payload bytes covered (typically DLC - 1).
 * @retval Computed CRC-8 byte.
 */
uint8_t rover_crc8_can_compute(uint16_t can_id, const uint8_t *payload, uint8_t payload_len);

/**
 * @brief  Compute UART bridge frame CRC-8 (CRC8_U) per ICD v3.0 section 5.
 *         Covers [id_lo, id_hi, len, payload[0 .. len - 1]].
 * @param  can_id  Encapsulated 11-bit CAN identifier (Little-Endian).
 * @param  payload Pointer to full CAN payload (including CAN internal CRC byte).
 * @param  len     CAN payload length (DLC, 0..8).
 * @retval Computed UART CRC-8 byte.
 */
uint8_t rover_crc8_uart_compute(uint16_t can_id, const uint8_t *payload, uint8_t len);

/**
 * @brief  Check whether a cyclic 8-bit sequence counter is strictly fresher
 *         than the last accepted value (ICD v3.0 section 4.2).
 * @param  new_seq  Received sequence counter (0..255).
 * @param  prev_seq Last accepted sequence counter (0..255).
 * @retval true if 1 <= ((new_seq - prev_seq) mod 256) <= 127, false otherwise.
 */
static inline bool rover_seq_is_fresh(uint8_t new_seq, uint8_t prev_seq)
{
  uint8_t delta = (uint8_t)(new_seq - prev_seq);
  return (delta >= 1U) && (delta <= 127U);
}

#ifdef __cplusplus
}
#endif

#endif /* ROVER_CRC8_H */

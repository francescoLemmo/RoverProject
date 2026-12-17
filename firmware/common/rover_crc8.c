/**
 * @file    rover_crc8.c
 * @brief   Implementation of CRC-8 (poly 0x07) for CAN and UART frames (ICD v3.0).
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

/* Includes ------------------------------------------------------------------*/
#include "rover_crc8.h"

/* Public functions ----------------------------------------------------------*/

uint8_t rover_crc8_update(uint8_t crc, const uint8_t *data, uint8_t len)
{
  if (data == NULL)
  {
    return crc;
  }

  for (uint8_t i = 0U; i < len; i++)
  {
    crc ^= data[i];
    for (uint8_t bit = 0U; bit < 8U; bit++)
    {
      if ((crc & 0x80U) != 0U)
      {
        crc = (uint8_t)((crc << 1) ^ ROVER_CRC8_POLY);
      }
      else
      {
        crc = (uint8_t)(crc << 1);
      }
    }
  }

  return crc;
}

uint8_t rover_crc8_can_compute(uint16_t can_id, const uint8_t *payload, uint8_t payload_len)
{
  uint8_t id_le[2];
  id_le[0] = (uint8_t)(can_id & 0xFFU);
  id_le[1] = (uint8_t)((can_id >> 8) & 0xFFU);

  uint8_t crc = rover_crc8_update(ROVER_CRC8_INIT, id_le, 2U);
  return rover_crc8_update(crc, payload, payload_len);
}

uint8_t rover_crc8_uart_compute(uint16_t can_id, const uint8_t *payload, uint8_t len)
{
  uint8_t hdr[3];
  hdr[0] = (uint8_t)(can_id & 0xFFU);
  hdr[1] = (uint8_t)((can_id >> 8) & 0xFFU);
  hdr[2] = len;

  uint8_t crc = rover_crc8_update(ROVER_CRC8_INIT, hdr, 3U);
  return rover_crc8_update(crc, payload, len);
}

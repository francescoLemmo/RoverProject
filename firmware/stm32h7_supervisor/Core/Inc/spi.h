/**
 * @file    spi.h
 * @brief   SPI5 (MCP2515 CAN) configuration interface for STM32H725IGT6.
 * @author  Team ConFiG
 * @date    2026-12-17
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

#ifndef SPI_H
#define SPI_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

extern SPI_HandleTypeDef hspi5;

/**
 * @brief Initialize SPI5 in 8-bit Mode 0 at ~4.30 MHz for HW-184 MCP2515.
 */
void MX_SPI5_Init(void);

#ifdef __cplusplus
}
#endif

#endif /* SPI_H */

/**
 * @file    usart.h
 * @brief   USART3 (ST-Link VCP debug console) interface for STM32H725IGT6.
 * @author  Team ConFiG
 * @date    2026-12-17
 *
 * @note    Manually written module (not auto-generated).
 *          UART4 is intentionally omitted to isolate connector J1 (H7 <-> G0).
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

#ifndef USART_H
#define USART_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

extern UART_HandleTypeDef huart3;

/**
 * @brief Initialize USART3 (PD8/PD9 ST-Link VCP) at 115200 bps, 8N1.
 */
void MX_USART3_UART_Init(void);

#ifdef __cplusplus
}
#endif

#endif /* USART_H */

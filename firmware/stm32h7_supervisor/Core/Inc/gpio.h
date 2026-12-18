/**
 * @file    gpio.h
 * @brief   GPIO initialization interface for STM32H725IGT6 supervisor.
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

#ifndef GPIO_H
#define GPIO_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

/**
 * @brief Initialize board LEDs, SPI5 CS (idle HIGH), PB1 CAN EXTI1,
 *        and isolate J1 motor-board pins (PE15/PA0/PA1 High-Z).
 */
void MX_GPIO_Init(void);

#ifdef __cplusplus
}
#endif

#endif /* GPIO_H */

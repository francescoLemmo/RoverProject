/**
 * @file    gateway_tasks.h
 * @brief   Public interface for the ESP32-S3 CAN-UART Gateway RTOS subsystem
 *          implementing ICD v3.0 sections 5 and 8.4.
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

#ifndef GATEWAY_TASKS_H
#define GATEWAY_TASKS_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdbool.h>

/**
 * @brief  Initialize TWAI (250 kbps, SP 75%), UART2 (115200 8N1), shared state,
 *         and spawn the 3 gateway FreeRTOS tasks (T_ESP_CAN2UART, T_ESP_UART2CAN,
 *         T_ESP_Diag).
 * @retval true on full initialization success, false on hardware/RTOS error.
 */
bool gateway_start(void);

#ifdef __cplusplus
}
#endif

#endif /* GATEWAY_TASKS_H */

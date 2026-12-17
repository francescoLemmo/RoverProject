/**
 * @file    ble_joystick.h
 * @brief   BLE HID Client (HOGP) host and normalized state interface for the
 *          8BitDo Ultimate 2C Wireless controller on ESP32-S3-N16R8
 *          (ICD v5.0 sections 2, 5 & 8.4).
 *
 *          Runs exclusively on Core 0 using NimBLE-Arduino so the Core 1
 *          real-time CAN <-> UART2 bridge remains completely isolated from
 *          BLE radio and GATT discovery overhead.
 *
 * @author  Team MiniRover (RTSA / EDC / AES)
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

#ifndef BLE_JOYSTICK_H
#define BLE_JOYSTICK_H

#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#ifdef __cplusplus
extern "C" {
#endif

#define BLE_JOY_MAX_REPORT_LEN (32U) /**< Maximum cached raw HID report payload [bytes] */

/**
 * @brief Normalized 8BitDo controller state ready for CAN 0x40B packing.
 */
typedef struct {
    int16_t  joy_x;          /**< Normalized X axis [-1000..+1000] (right = +, deadzone +/-5%) */
    int16_t  joy_y;          /**< Normalized Y axis [-1000..+1000] (up/fwd = +, deadzone +/-5%) */
    uint8_t  btn_estop;      /**< 1 while BTN1 (8BitDo 'B', B7 bit 1) is pressed */
    uint8_t  btn_rearm;      /**< 1 while BTN2 (8BitDo 'Start', B8 bit 3) is pressed */
    uint8_t  joy_valid;      /**< 1 while BLE HID link active and initial report received */
    uint8_t  battery_pct;    /**< Controller battery level [0..100 %] from HID B9 */
    uint32_t last_report_ms; /**< Kernel timestamp of latest gamepad HID notification [ms] */
    uint32_t report_count;   /**< Total gamepad HID notifications received */
} ble_joystick_state_t;

/**
 * @brief Snapshot of the latest raw BLE HID input report from the controller.
 */
typedef struct {
    bool     connected;                      /**< true while BLE link & HID notify active */
    uint32_t last_report_ms;                 /**< Kernel timestamp of last HID notify [ms] */
    uint32_t report_count;                   /**< Total HID notifications received */
    uint16_t char_handle;                    /**< GATT handle of last reporting characteristic */
    uint8_t  report_len;                     /**< Valid byte count in report[] */
    uint8_t  report[BLE_JOY_MAX_REPORT_LEN]; /**< Latest raw HID report bytes */
} ble_joystick_raw_t;

/**
 * @brief  Initialize NimBLE and spawn the BLE HID Host task pinned to Core 0.
 * @retval true if the host task started successfully, false otherwise.
 */
bool ble_joystick_start(void);

/**
 * @brief  Register the FreeRTOS task handle (T_ESP_BT_Joy) to wake immediately
 *         via xTaskNotifyGive() on a BTN1 (E-Stop) rising edge.
 * @param  task_handle Target task handle (or NULL to disable immediate wakeup).
 */
void ble_joystick_set_estop_notify_task(TaskHandle_t task_handle);

/**
 * @brief  Return true while the 8BitDo BLE HID controller is connected and
 *         subscribed to input report notifications.
 */
bool ble_joystick_is_connected(void);

/**
 * @brief  Copy the latest normalized joystick state atomically (safe from any task).
 *         Returns fail-safe zeroed axes and joy_valid=0 whenever disconnected.
 * @param  out_state Destination state structure (must not be NULL).
 */
void ble_joystick_get_state(ble_joystick_state_t *out_state);

/**
 * @brief  Copy the latest raw BLE HID snapshot atomically (safe from any task).
 * @param  out_raw Destination snapshot structure (must not be NULL).
 */
void ble_joystick_get_raw(ble_joystick_raw_t *out_raw);

#ifdef __cplusplus
}
#endif

#endif /* BLE_JOYSTICK_H */

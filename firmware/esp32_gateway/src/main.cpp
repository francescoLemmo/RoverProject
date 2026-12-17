/**
 * @file    main.cpp
 * @brief   Arduino-ESP32 bootstrap entry point for the Mini Rover CAN-UART
 *          Gateway on ESP32-S3-N16R8 (ICD v3.0).
 * @author  Team MiniRover (RTSA / EDC / AES)
 * @date    2026-12-14
 *
 * @note    Manually written module (not auto-generated).
 *          Initializes UART0 debug console and delegates all runtime behavior
 *          to the native ESP-IDF FreeRTOS tasks in gateway_tasks.c.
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

#include <Arduino.h>
#include <stdio.h>

#include "gateway_tasks.h"

void setup()
{
    Serial.begin(115200);
    delay(300);

    printf("\r\n==================================================\r\n");
    printf(" MiniRover ESP32-S3 Gateway & BLE Host (ICD v5.0)\r\n");
    printf("==================================================\r\n");

    if (!gateway_start()) {
        printf("[FATAL] Gateway startup failed — check wiring/config!\r\n");
    }

    /* Delete the unused Arduino loopTask; all work runs in RTOS gateway tasks */
    vTaskDelete(NULL);
}

void loop()
{
    /* Never reached */
}

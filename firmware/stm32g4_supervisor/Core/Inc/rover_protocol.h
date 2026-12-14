/**
 * @file    rover_protocol.h
 * @brief   Umbrella protocol header for the Mini Rover (ICD v3.0).
 *          Wraps the cantools-generated CAN database (minirover.h) and
 *          end-to-end CRC-8/sequence helpers (rover_crc8.h) with bus-level
 *          timing and tolerance constants.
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

#ifndef ROVER_PROTOCOL_H
#define ROVER_PROTOCOL_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include <stdint.h>
#include <stdbool.h>
#include "minirover.h"
#include "rover_crc8.h"

/* Classic CAN 2.0A Bus Limits -----------------------------------------------*/
#define CAN_STD_ID_MIN                (0x000U) /**< Minimum 11-bit standard CAN ID */
#define CAN_STD_ID_MAX                (0x7FFU) /**< Maximum 11-bit standard CAN ID */
#define CAN_MAX_DLC                   (8U)     /**< Maximum Classic CAN payload length [bytes] */

/* Logical Node Identifiers (3-bit SRC_NODE = CAN_ID & 0x07, ICD v3.0 §1.1) --*/
#define ROVER_NODE_NONE               (0U)     /**< Reserved / invalid node */
#define ROVER_NODE_H7                 (1U)     /**< STM32H725 primary supervisor */
#define ROVER_NODE_G4                 (2U)     /**< STM32G474RE secondary supervisor */
#define ROVER_NODE_ESP32              (3U)     /**< ESP32 CAN-UART gateway */
#define ROVER_NODE_G0                 (4U)     /**< STM32G071 motor actuation board */
#define ROVER_NODE_BROADCAST          (7U)     /**< Optional logical broadcast */

/* Scaling Constants ---------------------------------------------------------*/
#define CAN_TEMP_SCALE_CC             (100)    /**< Scale factor from degC to centi-degC */

/* Timeout & Consensus Thresholds (ICD v3.0 §4.2 & §6.2) ---------------------*/
#define ROVER_HB_TIMEOUT_MS           (60U)    /**< 20 ms frame heartbeat timeout (3 cycles) */
#define ROVER_G0_WDG_TIMEOUT_MS       (120U)   /**< G0 actuation watchdog timeout (6 cycles) */
#define ROVER_CONSENSUS_V_TOL_MMS     (50)     /**< Consensus linear speed tolerance [mm/s] */
#define ROVER_CONSENSUS_W_TOL_MRADS   (200)    /**< Consensus angular speed tolerance [mrad/s] */
#define ROVER_CONSENSUS_MAX_DISAGREE  (10U)    /**< Consecutive disagreement cycles (200 ms) */

#ifdef __cplusplus
}
#endif

#endif /* ROVER_PROTOCOL_H */

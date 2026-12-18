/**
 * @file    rover_protocol.h
 * @brief   Umbrella protocol header for the Mini Rover (ICD v5.0).
 *          Wraps the cantools-generated CAN database (minirover.h) and
 *          end-to-end CRC-8/sequence helpers (rover_crc8.h) with frozen
 *          bus-level timing, consensus, and safety threshold constants.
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

/* Classic CAN 2.0A Bus Limits (ICD v5.0 section 1.4) ------------------------*/
#define CAN_STD_ID_MIN                (0x000U) /**< Minimum 11-bit standard CAN ID */
#define CAN_STD_ID_MAX                (0x7FFU) /**< Maximum 11-bit standard CAN ID */
#define CAN_MAX_DLC                   (8U)     /**< Maximum Classic CAN payload length [bytes] */

/* Logical Node Identifiers (3-bit SRC_NODE = CAN_ID & 0x07, ICD v5.0 §1.1) --*/
#define ROVER_NODE_NONE               (0U)     /**< Reserved / invalid node */
#define ROVER_NODE_H7                 (1U)     /**< STM32H725 primary supervisor */
#define ROVER_NODE_G4                 (2U)     /**< STM32G474RE secondary supervisor */
#define ROVER_NODE_ESP32              (3U)     /**< ESP32-S3 CAN-UART gateway & BLE host */
#define ROVER_NODE_G0                 (4U)     /**< STM32G071 motor actuation board */
#define ROVER_NODE_BROADCAST          (7U)     /**< Optional logical broadcast */

/* Scaling Constants ---------------------------------------------------------*/
#define CAN_TEMP_SCALE_CC             (100)    /**< Scale factor from degC to centi-degC */

/* Timeout & Watchdog Hierarchy (ICD v5.0 sections 2 & 4.2) ------------------*/
#define ROVER_HB_TIMEOUT_MS           (60U)    /**< 20 ms frame heartbeat timeout (3 cycles) [ms] */
#define ROVER_G0_WDG_TIMEOUT_MS       (120U)   /**< G0 actuation watchdog timeout (6 cycles) [ms] */
#define ROVER_BLE_JOY_FRESH_MS        (200U)   /**< BLE HID report freshness limit on ESP32-S3 [ms] */
#define ROVER_STALL_TIMEOUT_MS        (300U)   /**< Mechanical motor stall detection window [ms] */

/* Distributed Consensus Thresholds (ICD v5.0 section 6.2) -------------------*/
#define ROVER_CONSENSUS_V_TOL_MMS     (50)     /**< Consensus linear speed tolerance [mm/s] */
#define ROVER_CONSENSUS_W_TOL_MRADS   (200)    /**< Consensus angular speed tolerance [mrad/s] */
#define ROVER_CONSENSUS_MAX_DISAGREE  (10U)    /**< Consecutive disagreement cycles (200 ms) */

/* Sonar & Moving-Obstacle Thresholds (ICD v5.0 section 2) -------------------*/
#define ROVER_SONAR_EMERG_CM          (70U)    /**< Sudden obstacle threshold (REQ-OBB-11) [cm] */
#define ROVER_SONAR_HARD_STOP_CM      (75U)    /**< Hard-stop override during avoidance (REQ-OBB-14) [cm] */
#define ROVER_SONAR_SIDE_FREE_CM      (100U)   /**< Minimum lateral clearance / degraded stop [cm] */
#define ROVER_SONAR_STATIC_BRAKE_CM   (150U)   /**< Front static-obstacle braking & start inhibit [cm] */
#define ROVER_SONAR_START_RELEASE_CM  (160U)   /**< Front clearance to release start inhibit [cm] */
#define ROVER_SONAR_MOV_MAX_CM        (300U)   /**< Max range for moving-obstacle band (REQ-OBB-14) [cm] */
#define ROVER_SONAR_HYST_CM           (10U)    /**< Band-edge hysteresis for moving obstacles [cm] */
#define ROVER_MOV_OBS_MIN_MS          (180U)   /**< Min inter-sonar transit time (2 TDM cycles) [ms] */
#define ROVER_MOV_OBS_MAX_MS          (3000U)  /**< Max inter-sonar transit time [ms] */

/* ToF & IMU Safety Thresholds (ICD v5.0 section 2, EDC) ---------------------*/
#define ROVER_TOF_OBS_CM              (15U)    /**< Short-range ToF obstacle (horizon rows 0..3) [cm] */
#define ROVER_TOF_START_INHIBIT_CM    (25U)    /**< Front ToF start-inhibit threshold (REQ-OBB-12) [cm] */
#define ROVER_TOF_CLIFF_CM            (25U)    /**< ToF cliff detection (floor rows 4..7) [cm] */
#define ROVER_PITCH_LIMIT_CDEG        (2000)   /**< Pitch safety threshold (+/-20.00 deg) [0.01 deg] */
#define ROVER_IMU_MISMATCH_CDEG       (1000)   /**< Cross-check |pitch_g0 - pitch_h7| threshold (10 deg) [0.01 deg] */

/* Thermal, Battery & Derating Thresholds (ICD v5.0 sections 2 & 7) ----------*/
#define ROVER_TEMP_WARN_CC            (5000)   /**< Thermal warning / derating threshold (50.00 C) [0.01 C] */
#define ROVER_TEMP_WARN_HYST_CC       (4700)   /**< Thermal warning recovery hysteresis (47.00 C) [0.01 C] */
#define ROVER_TEMP_CRIT_CC            (6000)   /**< Thermal critical stop threshold (60.00 C) [0.01 C] */
#define ROVER_TEMP_CRIT_DUR_MS        (3000U)  /**< Continuous duration above T_crit (15 * 200 ms) [ms] */

#define ROVER_VBAT_LOW_DV             (66U)    /**< Battery low derating threshold (6.6 V) [0.1 V] */
#define ROVER_VBAT_RECOVER_DV         (69U)    /**< Battery recovery hysteresis (6.9 V) [0.1 V] */
#define ROVER_VBAT_CRIT_DV            (60U)    /**< Battery critical cut-off (6.0 V) [0.1 V] */
#define ROVER_VBAT_LOW_DUR_MS         (1000U)  /**< Continuous duration below V_low (10 * 100 ms) [ms] */
#define ROVER_VBAT_CRIT_DUR_MS        (300U)   /**< Glitch filter below V_crit (3 * 100 ms) [ms] */

#define ROVER_JOY_DEADZONE            (50)     /**< Joystick central deadzone (+/-5% of 1000) */
#define ROVER_DEGRADED_SPEED_PCT      (50U)    /**< Single-fault degraded speed limit (REQ-OBB-17) [%] */
#define ROVER_MULTI_FAULT_SPEED_PCT   (30U)    /**< Multi-fault degraded speed limit (REQ-OPZ-05) [%] */

#ifdef __cplusplus
}
#endif

#endif /* ROVER_PROTOCOL_H */

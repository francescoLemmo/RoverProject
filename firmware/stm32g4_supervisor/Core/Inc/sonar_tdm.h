/**
 * @file    sonar_tdm.h
 * @brief   Time-Division Multiplexed (TDM) driver for 3x HC-SR04 ultrasonic
 *          sensors on NUCLEO-G474RE using TIM1 Input Capture (1 us/tick).
 *
 *          Hardware mapping (ICD v5.0 sections 1.5 & 8.3):
 *          - Left  (-45 deg, id=0): TRIG = PB10 (D6), ECHO = PA8  (D7, TIM1_CH1)
 *          - Front (  0 deg, id=1): TRIG = PB4  (D5), ECHO = PA9  (D8, TIM1_CH2)
 *          - Right (+45 deg, id=2): TRIG = PB5  (D4), ECHO = PA10 (D2, TIM1_CH3)
 *
 *          Includes the REQ-OBB-14 moving-obstacle tracker (150..300 cm band,
 *          180..3000 ms inter-sensor arrival window).
 *
 * @author  Team MiniRover (RTSA / EDC / AES)
 * @date    2026-12-16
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

#ifndef SONAR_TDM_H
#define SONAR_TDM_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include <stdint.h>
#include <stdbool.h>
#include "main.h"
#include "cmsis_os.h"
#include "rover_protocol.h"

/* Constants -----------------------------------------------------------------*/
#define SONAR_TDM_COUNT               (3U)     /**< Number of HC-SR04 sensors (L, F, R) */
#define SONAR_TDM_TRIG_PULSE_US       (12U)    /**< TRIG pulse width [us] (>= 10 us required) */
#define SONAR_TDM_ECHO_TIMEOUT_MS     (25U)    /**< Max wait for ECHO falling edge [ms] */
#define SONAR_TDM_MIN_VALID_US        (80U)    /**< Glitch reject floor [us] (< ~1.4 cm) */
#define SONAR_TDM_MAX_RANGE_CM        (400U)   /**< HC-SR04 rated maximum distance [cm] */
#define SONAR_TDM_IC_FILTER           (8U)     /**< TIM1 IC digital filter (f_DTS/8, N=6 -> ~2 us @ 24 MHz) */
#define SONAR_TDM_MAX_GLITCHES        (4U)     /**< Max sub-80 us glitches per slot before FAULT abort */
#define SONAR_TDM_FAULT_DEBOUNCE      (2U)     /**< Consecutive fault pings before dropping valid on healthy ch */

/* Moving-obstacle tracker thresholds (ICD v5.0 section 2 & 2.2, REQ-OBB-14) -*/
#define SONAR_MOV_MIN_DIST_CM         (150U)   /**< Lower bound of tracking band [cm] */
#define SONAR_MOV_MAX_DIST_CM         (300U)   /**< Upper bound of tracking band [cm] */
#define SONAR_MOV_HYST_CM             (10U)    /**< Band-exit hysteresis to reject static-wall jitter [cm] */
#define SONAR_MOV_EXIT_DEBOUNCE       (2U)     /**< Consecutive out-of-band pings before re-arming entry edge */
#define SONAR_MOV_OVERRIDE_CM         (75U)    /**< Immediate stop override threshold [cm] */
#define SONAR_MOV_DT_MIN_MS           (180U)   /**< Min inter-sensor delta-t (static reject) [ms] */
#define SONAR_MOV_DT_MAX_MS           (3000U)  /**< Max inter-sensor delta-t [ms] */
#define SONAR_MOV_HOLD_MAX_MS         (1500U)  /**< Max dynamic-evade hold duration [ms] */

/* Thread flag reserved for the owning TDM task ------------------------------*/
#define SONAR_TDM_FLAG_ECHO_DONE      (1U << 0) /**< Set by TIM1 CC ISR on ECHO falling edge */

/* Types ---------------------------------------------------------------------*/

/**
 * @brief Logical sensor indices aligned with DBC sonar_last_id values.
 */
typedef enum {
  SONAR_ID_LEFT  = MINIROVER_CAN_G4_SONARS_SONAR_LAST_ID_SONAR_LEFT_CHOICE,  /**< 0: Left (-45 deg) */
  SONAR_ID_FRONT = MINIROVER_CAN_G4_SONARS_SONAR_LAST_ID_SONAR_FRONT_CHOICE, /**< 1: Front (0 deg)  */
  SONAR_ID_RIGHT = MINIROVER_CAN_G4_SONARS_SONAR_LAST_ID_SONAR_RIGHT_CHOICE  /**< 2: Right (+45 deg)*/
} SonarId_t;

/**
 * @brief REQ-OBB-14 dynamic moving-obstacle evade direction hint for supervisor.
 */
typedef enum {
  SONAR_MOV_NONE        = 0U, /**< No moving obstacle detected */
  SONAR_MOV_EVADE_LEFT  = 1U, /**< Steer left  (L->F, L->R, or F->R) */
  SONAR_MOV_EVADE_RIGHT = 2U  /**< Steer right (R->F, R->L, or F->L) */
} SonarMovDir_t;

/**
 * @brief Atomic snapshot of the latest TDM sonar measurements and tracker state.
 */
typedef struct {
  uint16_t      dist_cm[SONAR_TDM_COUNT]; /**< Distances [cm], 4094=FAULT, 4095=NO_ECHO */
  uint8_t       valid[SONAR_TDM_COUNT];   /**< 1=healthy (incl. NO_ECHO), 0=SENSOR_FAULT */
  uint8_t       last_id;                  /**< Most recently pinged sensor (SonarId_t) */
  uint8_t       ready;                    /**< 1 once all 3 channels have completed >= 1 boot ping */
  SonarMovDir_t mov_dir;                  /**< Active REQ-OBB-14 evade direction */
  uint32_t      last_update_ms;           /**< Kernel tick of latest completed ping [ms] */
} SonarTdm_Snapshot_t;

/* Public API ----------------------------------------------------------------*/

/**
 * @brief  Initialize the TDM sonar driver and bind it to TIM1 and its owner task.
 *         Automatically calibrates TIM1 prescaler to 1 MHz (1 us/tick) and applies
 *         hardware digital input filtering (SONAR_TDM_IC_FILTER) on CH1..CH3.
 * @param  htim       Pointer to TIM1 handle initialized by MX_TIM1_Init().
 * @param  owner_task Thread handle of T_G4_Sonar_TDM (receives SONAR_TDM_FLAG_ECHO_DONE).
 */
void SonarTdm_Init(TIM_HandleTypeDef *htim, osThreadId_t owner_task);

/**
 * @brief  Execute one TDM ping cycle (rotates L -> F -> R), update the
 *         REQ-OBB-14 moving-obstacle tracker, and optionally return the new snapshot.
 * @note   Must be called exclusively from the owning task (T_G4_Sonar_TDM).
 *         Sleeps at 0% CPU on osThreadFlagsWait for up to SONAR_TDM_ECHO_TIMEOUT_MS.
 * @param  out_snap Optional pointer to receive the updated snapshot (may be NULL).
 */
void SonarTdm_Step(SonarTdm_Snapshot_t *out_snap);

/**
 * @brief  Copy the latest TDM sonar snapshot atomically (safe from any task).
 * @param  out_snap Destination snapshot structure (must not be NULL).
 */
void SonarTdm_GetSnapshot(SonarTdm_Snapshot_t *out_snap);

/**
 * @brief  Enable or disable the REQ-OBB-14 moving-obstacle tracker (ICD v5.0:
 *         active only in SYS_MODE_NORMAL). Disabling resets tracker state and
 *         clears mov_dir to SONAR_MOV_NONE immediately.
 * @note   Safe to call from any supervisor task.
 * @param  enabled true to enable tracking (NORMAL mode), false to disable/reset.
 */
void SonarTdm_SetTrackingEnabled(bool enabled);

/**
 * @brief  Reset the REQ-OBB-14 moving-obstacle tracker to IDLE (safe from any task).
 */
void SonarTdm_ResetTracker(void);

/**
 * @brief  TIM1 Input Capture interrupt handler to be invoked from
 *         HAL_TIM_IC_CaptureCallback().
 * @param  htim Pointer to timer handle passed by HAL.
 */
void SonarTdm_HandleCaptureIsr(TIM_HandleTypeDef *htim);

#ifdef __cplusplus
}
#endif

#endif /* SONAR_TDM_H */

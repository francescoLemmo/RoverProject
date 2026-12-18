/**
 * @file    h7_state.h
 * @brief   Thread-safe replicated Global State, CAN RX frame ingestion, and
 *          lock-free event log ring buffer for STM32H725IGT6 (ICD v5.0).
 * @author  Team ConFiG
 * @date    2026-12-18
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

#ifndef H7_STATE_H
#define H7_STATE_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include <stdint.h>
#include <stdbool.h>
#include "rover_protocol.h"
#include "mcp2515.h"

/* Freshness timeouts per ICD v5.0 section 4.2 (3 * T_frame) -----------------*/
#define H7_TIMEOUT_PARTNER_MS    (ROVER_HB_TIMEOUT_MS) /**< 0x10A G4_CONSENSUS (20 ms -> 60 ms) */
#define H7_TIMEOUT_G0_ODOM_MS    (ROVER_HB_TIMEOUT_MS) /**< 0x30C G0_ODOM      (20 ms -> 60 ms) */
#define H7_TIMEOUT_JOYSTICK_MS   (ROVER_HB_TIMEOUT_MS) /**< 0x40B JOYSTICK     (20 ms -> 60 ms) */
#define H7_TIMEOUT_SONARS_MS     (90U)                 /**< 0x412 G4_SONARS    (30 ms -> 90 ms) */
#define H7_TIMEOUT_G0_IMU_MS     (120U)                /**< 0x314 G0_IMU       (40 ms -> 120 ms) */
#define H7_TIMEOUT_G0_POSE_MS    (120U)                /**< 0x31C G0_POSE      (40 ms -> 120 ms) */
#define H7_TIMEOUT_G4_DIAG_MS    (600U)                /**< 0x50A G4_DIAG      (200 ms -> 600 ms) */
#define H7_TIMEOUT_ESP_DIAG_MS   (600U)                /**< 0x513 ESP32_DIAG   (200 ms -> 600 ms) */

#define H7_LOG_RING_CAPACITY     (32U)                 /**< Power-of-two event ring capacity */

/* Exported types ------------------------------------------------------------*/

/** @brief Per-frame sequence freshness and RX diagnostics. */
typedef struct {
  bool     valid;
  uint8_t  prev_seq;
  uint32_t last_rx_tick;
  uint32_t rx_count;
  uint32_t lost_count;
} H7_RxMeta_t;

/** @brief Local H7 health & battery partition owned by T_H7_Health. */
typedef struct {
  uint8_t  vbat_dv;          /**< Battery voltage [0.1 V] */
  bool     vbat_low;         /**< Debounced low-battery state (< 6.6 V) */
  bool     vbat_crit;        /**< Debounced critical battery state (< 6.0 V) */
  bool     sd_ok;            /**< Storage backend healthy */
  uint32_t updated_tick;
} H7_LocalHealth_t;

/** @brief Local H7 MEMS partition owned by T_H7_MEMS (50 Hz). */
typedef struct {
  int16_t  pitch_cdeg;       /**< Pitch [0.01 deg] */
  int16_t  roll_cdeg;        /**< Roll [0.01 deg] */
  int16_t  yaw_rate_mrads;   /**< Yaw rate [0.001 rad/s] */
  uint16_t heading_cdeg;     /**< Heading [0.01 deg, 0..35999] */
  bool     imu_ok;
  bool     mag_ok;
  bool     heading_valid;
  uint32_t updated_tick;
} H7_LocalMems_t;

/** @brief Local H7 ToF perception partition owned by T_H7_ToF_Percep (50 ms). */
typedef struct {
  uint8_t  tof_left_cm;      /**< 255 = out of range */
  uint8_t  tof_front_cm;
  uint8_t  tof_right_cm;
  bool     tof_ok;
  bool     cliff;            /**< Floor rows 4..7 > 25 cm */
  bool     obs_15cm;         /**< Horizon rows 0..3 < 15 cm */
  uint32_t updated_tick;
} H7_LocalTof_t;

/** @brief Complete replicated Global State on STM32H725 (ICD v5.0 §3.3). */
typedef struct {
  /* Remote CAN partitions */
  H7_RxMeta_t                        g4_estop_meta;
  struct minirover_can_g4_estop_t    g4_estop;

  H7_RxMeta_t                        g4_cons_meta;
  struct minirover_can_g4_consensus_t g4_cons;

  H7_RxMeta_t                        g4_act_meta;
  struct minirover_can_g4_actuation_cmd_t g4_act;

  H7_RxMeta_t                        g0_odom_meta;
  struct minirover_can_g0_odom_t     g0_odom;

  H7_RxMeta_t                        g0_imu_meta;
  struct minirover_can_g0_imu_t      g0_imu;

  H7_RxMeta_t                        g0_pose_meta;
  struct minirover_can_g0_pose_t     g0_pose;

  H7_RxMeta_t                        joy_meta;
  struct minirover_can_esp32_joystick_t joy;

  H7_RxMeta_t                        sonars_meta;
  struct minirover_can_g4_sonars_t   sonars;

  H7_RxMeta_t                        g4_diag_meta;
  struct minirover_can_g4_diag_t     g4_diag;

  H7_RxMeta_t                        esp_diag_meta;
  struct minirover_can_esp32_diag_t  esp_diag;

  /* Local H7 partitions */
  H7_LocalHealth_t                   health;
  H7_LocalMems_t                     mems;
  H7_LocalTof_t                      tof;

  /* Bus & protocol error counters */
  uint32_t                           total_rx_ok;
  uint32_t                           total_crc_err;
  uint32_t                           total_seq_err;
  uint8_t                            can_err_cnt;      /**< Saturating 0..255 for 0x519 */
} H7_GlobalState_t;

/** @brief Result flags returned by H7_State_IngestCanFrame(). */
typedef struct {
  bool    accepted;          /**< Frame passed CRC-8 and sequence freshness */
  bool    urgent_estop;      /**< True if 0x00A received or 0x40B btn_estop == 1 */
  uint8_t estop_reason;      /**< StopReason_t associated with urgent_estop */
  uint8_t estop_hard_lock;   /**< hard_lock flag if urgent_estop from 0x00A */
} H7_IngestResult_t;

/** @brief Compact log record queued for T_H7_SDLog (REQ-OPZ-01). */
typedef struct {
  uint32_t tick_ms;
  uint8_t  event_type;       /**< 1=ModeChange, 2=Fault, 3=Disagreement, 4=EStop, 5=Rearm */
  uint8_t  sys_mode;
  uint8_t  stop_reason;
  uint8_t  fault_mask;
  int16_t  v_ref_mms;
  int16_t  w_ref_mrads;
} H7_LogRecord_t;

/* Exported functions --------------------------------------------------------*/

/**
 * @brief Initialize global state mutex, state defaults, and event ring buffer.
 */
void H7_State_Init(void);

/**
 * @brief Validate CRC-8 + seq_cnt, unpack a received CAN frame, and update state.
 * @param frame  Received Classic CAN 2.0A frame.
 * @param now_ms Current FreeRTOS tick [ms].
 * @return H7_IngestResult_t indicating acceptance and immediate E-Stop triggers.
 */
H7_IngestResult_t H7_State_IngestCanFrame(const MCP2515_Frame_t *frame, uint32_t now_ms);

/**
 * @brief Copy a consistent snapshot of the entire Global State under mutex.
 * @param out Destination snapshot struct.
 */
void H7_State_GetSnapshot(H7_GlobalState_t *out);

/** @brief Update local H7 Health partition under mutex. */
void H7_State_SetLocalHealth(const H7_LocalHealth_t *health);

/** @brief Update local H7 MEMS partition under mutex. */
void H7_State_SetLocalMems(const H7_LocalMems_t *mems);

/** @brief Update local H7 ToF partition under mutex. */
void H7_State_SetLocalTof(const H7_LocalTof_t *tof);

/** @brief Increment saturating CAN error counter (e.g. on TX error). */
void H7_State_IncCanErr(void);

/** @brief Helper checking if a received partition is valid and within timeout. */
static inline bool H7_RxMeta_IsFresh(const H7_RxMeta_t *m, uint32_t now_ms, uint32_t timeout_ms)
{
  return m->valid && ((uint32_t)(now_ms - m->last_rx_tick) <= timeout_ms);
}

/** @brief Push one event record into the non-blocking log ring buffer. */
bool H7_Log_Push(const H7_LogRecord_t *rec);

/** @brief Pop one event record from the log ring buffer (called by T_H7_SDLog). */
bool H7_Log_Pop(H7_LogRecord_t *rec);

/** @brief Number of dropped log records due to ring-buffer saturation. */
uint32_t H7_Log_GetDroppedCount(void);

#ifdef __cplusplus
}
#endif

#endif /* H7_STATE_H */

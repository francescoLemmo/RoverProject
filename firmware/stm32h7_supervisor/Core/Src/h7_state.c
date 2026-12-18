/**
 * @file    h7_state.c
 * @brief   Thread-safe replicated Global State and event log ring buffer
 *          implementation for STM32H725IGT6 (ICD v5.0 sections 3.3 & 4.2).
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

/* Includes ------------------------------------------------------------------*/
#include "h7_state.h"
#include "cmsis_os.h"
#include <string.h>

/* Private variables ---------------------------------------------------------*/
static H7_GlobalState_t g_state;
static osMutexId_t      g_state_mutex = NULL;

static const osMutexAttr_t g_state_mutex_attr = {
  .name      = "H7_GlobalState_Mtx",
  .attr_bits = osMutexPrioInherit
};

/* Ring buffer for T_H7_SDLog */
static H7_LogRecord_t   g_log_ring[H7_LOG_RING_CAPACITY];
static uint32_t         g_log_head    = 0U;
static uint32_t         g_log_tail    = 0U;
static uint32_t         g_log_dropped = 0U;

/* Private helpers -----------------------------------------------------------*/

static bool rx_meta_accept(H7_RxMeta_t *meta,
                           uint8_t new_seq,
                           uint32_t now_ms,
                           uint32_t resync_ms)
{
  /* Initial sync or clean re-sync after peer outage/reboot (aligned with G4) */
  if (!meta->valid || ((uint32_t)(now_ms - meta->last_rx_tick) > resync_ms))
  {
    meta->valid        = true;
    meta->prev_seq     = new_seq;
    meta->last_rx_tick = now_ms;
    meta->rx_count++;
    return true;
  }

  if (rover_seq_is_fresh(new_seq, meta->prev_seq))
  {
    uint8_t delta = (uint8_t)(new_seq - meta->prev_seq);
    if (delta > 1U)
    {
      meta->lost_count += (uint32_t)(delta - 1U);
    }
    meta->prev_seq     = new_seq;
    meta->last_rx_tick = now_ms;
    meta->rx_count++;
    return true;
  }

  return false;
}

static inline void lock_state(void)
{
  if (g_state_mutex != NULL)
  {
    (void)osMutexAcquire(g_state_mutex, osWaitForever);
  }
}

static inline void unlock_state(void)
{
  if (g_state_mutex != NULL)
  {
    (void)osMutexRelease(g_state_mutex);
  }
}

/* Public functions ----------------------------------------------------------*/

void H7_State_Init(void)
{
  memset(&g_state, 0, sizeof(g_state));

  /* Safe sensor defaults prior to first valid sample */
  g_state.sonars.sonar_front_cm = MINIROVER_CAN_G4_SONARS_SONAR_FRONT_CM_NO_ECHO_CHOICE;
  g_state.sonars.sonar_left_cm  = MINIROVER_CAN_G4_SONARS_SONAR_LEFT_CM_NO_ECHO_CHOICE;
  g_state.sonars.sonar_right_cm = MINIROVER_CAN_G4_SONARS_SONAR_RIGHT_CM_NO_ECHO_CHOICE;
  g_state.tof.tof_left_cm       = 255U;
  g_state.tof.tof_front_cm      = 255U;
  g_state.tof.tof_right_cm      = 255U;

  g_log_head    = 0U;
  g_log_tail    = 0U;
  g_log_dropped = 0U;

  if (g_state_mutex == NULL)
  {
    g_state_mutex = osMutexNew(&g_state_mutex_attr);
  }
}

H7_IngestResult_t H7_State_IngestCanFrame(const MCP2515_Frame_t *frame, uint32_t now_ms)
{
  H7_IngestResult_t res = {0};
  uint8_t calc_crc;

  if ((frame == NULL) || (frame->dlc < 2U) || (frame->dlc > CAN_MAX_DLC))
  {
    return res;
  }

  /* End-to-end CRC-8 verification covering full 16-bit CAN ID (ICD v5.0 §4.2) */
  calc_crc = rover_crc8_can_compute(frame->std_id, frame->data, (uint8_t)(frame->dlc - 1U));
  if (calc_crc != frame->data[frame->dlc - 1U])
  {
    lock_state();
    g_state.total_crc_err++;
    if (g_state.can_err_cnt < 255U)
    {
      g_state.can_err_cnt++;
    }
    unlock_state();
    return res;
  }

  lock_state();

  switch (frame->std_id)
  {
    case MINIROVER_CAN_G4_ESTOP_FRAME_ID:
      if (frame->dlc == MINIROVER_CAN_G4_ESTOP_LENGTH)
      {
        struct minirover_can_g4_estop_t msg;
        if ((minirover_can_g4_estop_unpack(&msg, frame->data, frame->dlc) == 0) &&
            rx_meta_accept(&g_state.g4_estop_meta, msg.seq_cnt, now_ms, ROVER_G0_WDG_TIMEOUT_MS))
        {
          g_state.g4_estop    = msg;
          res.accepted        = true;
          res.urgent_estop    = true;
          res.estop_reason    = msg.stop_reason;
          res.estop_hard_lock = msg.hard_lock;
        }
        else
        {
          g_state.total_seq_err++;
        }
      }
      break;

    case MINIROVER_CAN_G4_CONSENSUS_FRAME_ID:
      if (frame->dlc == MINIROVER_CAN_G4_CONSENSUS_LENGTH)
      {
        struct minirover_can_g4_consensus_t msg;
        if ((minirover_can_g4_consensus_unpack(&msg, frame->data, frame->dlc) == 0) &&
            rx_meta_accept(&g_state.g4_cons_meta, msg.seq_cnt, now_ms, ROVER_G0_WDG_TIMEOUT_MS))
        {
          g_state.g4_cons = msg;
          res.accepted    = true;
        }
        else
        {
          g_state.total_seq_err++;
        }
      }
      break;

    case MINIROVER_CAN_G4_ACTUATION_CMD_FRAME_ID:
      if (frame->dlc == MINIROVER_CAN_G4_ACTUATION_CMD_LENGTH)
      {
        struct minirover_can_g4_actuation_cmd_t msg;
        if ((minirover_can_g4_actuation_cmd_unpack(&msg, frame->data, frame->dlc) == 0) &&
            rx_meta_accept(&g_state.g4_act_meta, msg.seq_cnt, now_ms, ROVER_G0_WDG_TIMEOUT_MS))
        {
          g_state.g4_act = msg;
          res.accepted   = true;
        }
        else
        {
          g_state.total_seq_err++;
        }
      }
      break;

    case MINIROVER_CAN_G0_ODOM_FRAME_ID:
      if (frame->dlc == MINIROVER_CAN_G0_ODOM_LENGTH)
      {
        struct minirover_can_g0_odom_t msg;
        if ((minirover_can_g0_odom_unpack(&msg, frame->data, frame->dlc) == 0) &&
            rx_meta_accept(&g_state.g0_odom_meta, msg.seq_cnt, now_ms, ROVER_G0_WDG_TIMEOUT_MS))
        {
          g_state.g0_odom = msg;
          res.accepted    = true;
        }
        else
        {
          g_state.total_seq_err++;
        }
      }
      break;

    case MINIROVER_CAN_G0_IMU_FRAME_ID:
      if (frame->dlc == MINIROVER_CAN_G0_IMU_LENGTH)
      {
        struct minirover_can_g0_imu_t msg;
        if ((minirover_can_g0_imu_unpack(&msg, frame->data, frame->dlc) == 0) &&
            rx_meta_accept(&g_state.g0_imu_meta, msg.seq_cnt, now_ms, H7_TIMEOUT_G0_IMU_MS))
        {
          g_state.g0_imu = msg;
          res.accepted   = true;
        }
        else
        {
          g_state.total_seq_err++;
        }
      }
      break;

    case MINIROVER_CAN_G0_POSE_FRAME_ID:
      if (frame->dlc == MINIROVER_CAN_G0_POSE_LENGTH)
      {
        struct minirover_can_g0_pose_t msg;
        if ((minirover_can_g0_pose_unpack(&msg, frame->data, frame->dlc) == 0) &&
            rx_meta_accept(&g_state.g0_pose_meta, msg.seq_cnt, now_ms, H7_TIMEOUT_G0_POSE_MS))
        {
          g_state.g0_pose = msg;
          res.accepted    = true;
        }
        else
        {
          g_state.total_seq_err++;
        }
      }
      break;

    case MINIROVER_CAN_ESP32_JOYSTICK_FRAME_ID:
      if (frame->dlc == MINIROVER_CAN_ESP32_JOYSTICK_LENGTH)
      {
        struct minirover_can_esp32_joystick_t msg;
        if ((minirover_can_esp32_joystick_unpack(&msg, frame->data, frame->dlc) == 0) &&
            rx_meta_accept(&g_state.joy_meta, msg.seq_cnt, now_ms, ROVER_G0_WDG_TIMEOUT_MS))
        {
          g_state.joy  = msg;
          res.accepted = true;
          if ((msg.joy_valid != 0U) && (msg.btn_estop != 0U))
          {
            res.urgent_estop    = true;
            res.estop_reason    = MINIROVER_CAN_H7_ESTOP_STOP_REASON_STOP_USER_BUTTON_CHOICE;
            res.estop_hard_lock = 0U;
          }
        }
        else
        {
          g_state.total_seq_err++;
        }
      }
      break;

    case MINIROVER_CAN_G4_SONARS_FRAME_ID:
      if (frame->dlc == MINIROVER_CAN_G4_SONARS_LENGTH)
      {
        struct minirover_can_g4_sonars_t msg;
        if ((minirover_can_g4_sonars_unpack(&msg, frame->data, frame->dlc) == 0) &&
            rx_meta_accept(&g_state.sonars_meta, msg.seq_cnt, now_ms, ROVER_G0_WDG_TIMEOUT_MS))
        {
          g_state.sonars = msg;
          res.accepted   = true;
        }
        else
        {
          g_state.total_seq_err++;
        }
      }
      break;

    case MINIROVER_CAN_G4_DIAG_FRAME_ID:
      if (frame->dlc == MINIROVER_CAN_G4_DIAG_LENGTH)
      {
        struct minirover_can_g4_diag_t msg;
        if ((minirover_can_g4_diag_unpack(&msg, frame->data, frame->dlc) == 0) &&
            rx_meta_accept(&g_state.g4_diag_meta, msg.seq_cnt, now_ms, H7_TIMEOUT_G4_DIAG_MS))
        {
          g_state.g4_diag = msg;
          res.accepted    = true;
        }
        else
        {
          g_state.total_seq_err++;
        }
      }
      break;

    case MINIROVER_CAN_ESP32_DIAG_FRAME_ID:
      if (frame->dlc == MINIROVER_CAN_ESP32_DIAG_LENGTH)
      {
        struct minirover_can_esp32_diag_t msg;
        if ((minirover_can_esp32_diag_unpack(&msg, frame->data, frame->dlc) == 0) &&
            rx_meta_accept(&g_state.esp_diag_meta, msg.seq_cnt, now_ms, H7_TIMEOUT_ESP_DIAG_MS))
        {
          g_state.esp_diag = msg;
          res.accepted     = true;
        }
        else
        {
          g_state.total_seq_err++;
        }
      }
      break;

    default:
      break;
  }

  if (res.accepted)
  {
    g_state.total_rx_ok++;
  }

  unlock_state();
  return res;
}

void H7_State_GetSnapshot(H7_GlobalState_t *out)
{
  if (out == NULL)
  {
    return;
  }
  lock_state();
  *out = g_state;
  unlock_state();
}

void H7_State_SetLocalHealth(const H7_LocalHealth_t *health)
{
  if (health == NULL)
  {
    return;
  }
  lock_state();
  g_state.health = *health;
  unlock_state();
}

void H7_State_SetLocalMems(const H7_LocalMems_t *mems)
{
  if (mems == NULL)
  {
    return;
  }
  lock_state();
  g_state.mems = *mems;
  unlock_state();
}

void H7_State_SetLocalTof(const H7_LocalTof_t *tof)
{
  if (tof == NULL)
  {
    return;
  }
  lock_state();
  g_state.tof = *tof;
  unlock_state();
}

void H7_State_IncCanErr(void)
{
  lock_state();
  if (g_state.can_err_cnt < 255U)
  {
    g_state.can_err_cnt++;
  }
  unlock_state();
}

bool H7_Log_Push(const H7_LogRecord_t *rec)
{
  bool ok = false;
  if (rec == NULL)
  {
    return false;
  }

  lock_state();
  if ((g_log_head - g_log_tail) < H7_LOG_RING_CAPACITY)
  {
    g_log_ring[g_log_head & (H7_LOG_RING_CAPACITY - 1U)] = *rec;
    g_log_head++;
    ok = true;
  }
  else
  {
    g_log_dropped++;
  }
  unlock_state();
  return ok;
}

bool H7_Log_Pop(H7_LogRecord_t *rec)
{
  bool ok = false;
  if (rec == NULL)
  {
    return false;
  }

  lock_state();
  if (g_log_head != g_log_tail)
  {
    *rec = g_log_ring[g_log_tail & (H7_LOG_RING_CAPACITY - 1U)];
    g_log_tail++;
    ok = true;
  }
  unlock_state();
  return ok;
}

uint32_t H7_Log_GetDroppedCount(void)
{
  uint32_t cnt;
  lock_state();
  cnt = g_log_dropped;
  unlock_state();
  return cnt;
}

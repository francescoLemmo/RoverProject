/**
 * @file    h7_supervisor_sf.c
 * @brief   Reference C implementation of the H7 Primary Supervisor decision
 *          engine (ICD v5.0 sections 2, 6, 7). Structured to mirror the
 *          H7_Supervisor MATLAB/Stateflow chart 1:1.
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
#include "h7_supervisor_sf.h"
#include <string.h>

/* Shorthand aliases for cantools enum choices -------------------------------*/
#define MODE_INIT          MINIROVER_CAN_H7_CONSENSUS_SYS_MODE_SYS_MODE_INIT_CHOICE
#define MODE_NORMAL        MINIROVER_CAN_H7_CONSENSUS_SYS_MODE_SYS_MODE_NORMAL_CHOICE
#define MODE_DEGRADED      MINIROVER_CAN_H7_CONSENSUS_SYS_MODE_SYS_MODE_DEGRADED_CHOICE
#define MODE_EMERGENCY     MINIROVER_CAN_H7_CONSENSUS_SYS_MODE_SYS_MODE_EMERGENCY_CHOICE

#define DERATE_NONE        MINIROVER_CAN_H7_CONSENSUS_DERATING_LVL_DERATING_NONE_CHOICE
#define DERATE_50          MINIROVER_CAN_H7_CONSENSUS_DERATING_LVL_DERATING_50_PCT_CHOICE
#define DERATE_30          MINIROVER_CAN_H7_CONSENSUS_DERATING_LVL_DERATING_30_PCT_CHOICE
#define DERATE_STOP        MINIROVER_CAN_H7_CONSENSUS_DERATING_LVL_DERATING_STOP_CHOICE

#define CMD_STOP           MINIROVER_CAN_H7_CONSENSUS_MANEUVER_CMD_CMD_STOP_CHOICE
#define CMD_DRIVE_MANUAL   MINIROVER_CAN_H7_CONSENSUS_MANEUVER_CMD_CMD_DRIVE_MANUAL_CHOICE
#define CMD_BRAKE_SMOOTH   MINIROVER_CAN_H7_CONSENSUS_MANEUVER_CMD_CMD_BRAKE_SMOOTH_CHOICE
#define CMD_BRAKE_EMERG    MINIROVER_CAN_H7_CONSENSUS_MANEUVER_CMD_CMD_BRAKE_EMERGENCY_CHOICE
#define CMD_EVADE_L        MINIROVER_CAN_H7_CONSENSUS_MANEUVER_CMD_CMD_EVADE_LEFT_CHOICE
#define CMD_EVADE_R        MINIROVER_CAN_H7_CONSENSUS_MANEUVER_CMD_CMD_EVADE_RIGHT_CHOICE
#define CMD_ROT_ESC_L      MINIROVER_CAN_H7_CONSENSUS_MANEUVER_CMD_CMD_ROTATE_ESCAPE_L_CHOICE
#define CMD_ROT_ESC_R      MINIROVER_CAN_H7_CONSENSUS_MANEUVER_CMD_CMD_ROTATE_ESCAPE_R_CHOICE
#define CMD_REV_EVADE      MINIROVER_CAN_H7_CONSENSUS_MANEUVER_CMD_CMD_REVERSE_EVADE_CHOICE
#define CMD_BRAKE_DOWNHILL MINIROVER_CAN_H7_CONSENSUS_MANEUVER_CMD_CMD_BRAKE_DOWNHILL_CHOICE

#define STOP_NONE          MINIROVER_CAN_H7_ESTOP_STOP_REASON_STOP_NONE_CHOICE
#define STOP_USER_BTN      MINIROVER_CAN_H7_ESTOP_STOP_REASON_STOP_USER_BUTTON_CHOICE
#define STOP_THERMAL_CRIT  MINIROVER_CAN_H7_ESTOP_STOP_REASON_STOP_THERMAL_CRIT_CHOICE
#define STOP_ACT_FAULT     MINIROVER_CAN_H7_ESTOP_STOP_REASON_STOP_ACTUATOR_FAULT_CHOICE
#define STOP_ODOM_FAULT    MINIROVER_CAN_H7_ESTOP_STOP_REASON_STOP_ODOM_FAULT_CHOICE
#define STOP_DUAL_IMU      MINIROVER_CAN_H7_ESTOP_STOP_REASON_STOP_DUAL_IMU_FAULT_CHOICE
#define STOP_STALL         MINIROVER_CAN_H7_ESTOP_STOP_REASON_STOP_MOTOR_STALL_CHOICE
#define STOP_COMM_LOST     MINIROVER_CAN_H7_ESTOP_STOP_REASON_STOP_COMM_LOST_CHOICE
#define STOP_BATT_CRIT     MINIROVER_CAN_H7_ESTOP_STOP_REASON_STOP_BATTERY_CRIT_CHOICE

#define THERM_WARN         MINIROVER_CAN_G4_DIAG_THERMAL_STATE_THERMAL_WARN_CHOICE
#define THERM_CRIT         MINIROVER_CAN_G4_DIAG_THERMAL_STATE_THERMAL_CRIT_CHOICE

/* Fault mask bit positions (ICD v5.0 section 3.2 Sup_FaultMask) -------------*/
#define FM_PARTNER_LOST    (1U << 0)
#define FM_G0_ESP_LOST     (1U << 1)
#define FM_JOY_LOST        (1U << 2)
#define FM_SONAR_FAULT     (1U << 3)
#define FM_TOF_MAG_FAULT   (1U << 4)
#define FM_THERMAL_ALERT   (1U << 5)
#define FM_BATTERY_LOW     (1U << 6)
#define FM_CRITICAL_FAULT  (1U << 7)

#define SONAR_NO_ECHO      (4095U)
#define SONAR_FAULT_VAL    (4094U)

/* Private helpers -----------------------------------------------------------*/

static int16_t abs_i16(int16_t x)
{
  return (x < 0) ? (int16_t)(-x) : x;
}

static bool sonar_is_ok(uint8_t valid_bit, uint16_t dist_cm)
{
  return (valid_bit != 0U) && (dist_cm < SONAR_FAULT_VAL);
}

static uint16_t sonar_effective(uint8_t valid_bit, uint16_t dist_cm)
{
  return sonar_is_ok(valid_bit, dist_cm) ? dist_cm : SONAR_NO_ECHO;
}

static uint16_t sonar_by_id(uint8_t id, uint16_t s_l, uint16_t s_f, uint16_t s_r)
{
  if (id == 1U) { return s_l; }
  if (id == 2U) { return s_f; }
  if (id == 3U) { return s_r; }
  return SONAR_NO_ECHO;
}

static bool in_mov_band(uint16_t cm)
{
  return (cm >= (ROVER_SONAR_STATIC_BRAKE_CM - ROVER_SONAR_HYST_CM)) &&
         (cm <= (ROVER_SONAR_MOV_MAX_CM + ROVER_SONAR_HYST_CM));
}

static uint8_t select_evade_cmd(uint8_t first_id, uint8_t second_id)
{
  /* ICD v5.0 section 2 (REQ-OBB-14):
   * L->F, L->R => LEFT; R->F, R->L => RIGHT; F->R => LEFT; F->L => RIGHT */
  if (first_id == 1U) { return CMD_EVADE_L; }
  if (first_id == 3U) { return CMD_EVADE_R; }
  if ((first_id == 2U) && (second_id == 3U)) { return CMD_EVADE_L; }
  if ((first_id == 2U) && (second_id == 1U)) { return CMD_EVADE_R; }
  return 0U;
}

static int16_t scale_derated(int16_t nom_val, uint8_t derating_lvl)
{
  int32_t pct = 100;
  if (derating_lvl == DERATE_50)        { pct = (int32_t)ROVER_DEGRADED_SPEED_PCT; }
  else if (derating_lvl == DERATE_30)   { pct = (int32_t)ROVER_MULTI_FAULT_SPEED_PCT; }
  else if (derating_lvl == DERATE_STOP) { pct = 0; }
  return (int16_t)(((int32_t)nom_val * pct) / 100);
}

/* Public functions ----------------------------------------------------------*/

void H7_Supervisor_Init(H7_Supervisor_Ctx_t *ctx)
{
  if (ctx == NULL)
  {
    return;
  }
  memset(ctx, 0, sizeof(*ctx));
  ctx->sys_mode = MODE_INIT;
}

void H7_Supervisor_Step(H7_Supervisor_Ctx_t *ctx,
                        const H7_Supervisor_In_t *in,
                        H7_Supervisor_Out_t *out)
{
  if ((ctx == NULL) || (in == NULL) || (out == NULL))
  {
    return;
  }

  uint8_t prev_mode = ctx->sys_mode;
  memset(out, 0, sizeof(*out));

  /* Track initial liveness so boot before peers arrive stays in INIT cleanly */
  if (in->g4_cons_fresh) { ctx->ever_saw_g4 = 1U; }
  if (in->g0_odom_fresh) { ctx->ever_saw_g0 = 1U; }

  int16_t v_meas = (int16_t)(((int32_t)in->v_l_meas + (int32_t)in->v_r_meas) / 2);
  bool rover_stopped = (!in->g0_odom_fresh) || (abs_i16(v_meas) < H7_SUP_STOPPED_SPEED_MMS);

  bool btn_rearm_rising = (in->btn_rearm != 0U) && (ctx->prev_btn_rearm == 0U);
  ctx->prev_btn_rearm   = in->btn_rearm;

  bool stick_centered = (abs_i16(in->joy_x) <= ROVER_JOY_DEADZONE) &&
                        (abs_i16(in->joy_y) <= ROVER_JOY_DEADZONE);

  /* --- 1. Partner heartbeat timeout isolation (> 60 ms, §6.3) --- */
  if (ctx->ever_saw_g4 && !in->g4_cons_fresh)
  {
    ctx->partner_isolated  = 1U;
    ctx->partner_ok_timing = 0U;
  }

  /* --- 2. Evaluate Category B critical faults (§7) --- */
  uint8_t crit_reason    = STOP_NONE;
  uint8_t crit_hard_lock = 0U;
  bool joy_ok            = (in->joy_fresh != 0U) && (in->joy_valid != 0U);
  bool btn_estop_active  = joy_ok && (in->btn_estop != 0U);

  /* Expire Rearm grace window once G4 has had time to stop repeating 0x00A */
  if (ctx->rearm_grace_active && ((int32_t)(in->now_ms - ctx->rearm_grace_until_ms) >= 0))
  {
    ctx->rearm_grace_active = 0U;
  }

  /* Allow synchronized BTN2 Rearm to clear a soft (non-hard_lock) 0x00A
   * still lingering in H7's 60 ms freshness window on the same cycle. */
  bool soft_g4_estop_clearable = (ctx->sys_mode == MODE_EMERGENCY) &&
                                 (ctx->hard_lock == 0U) &&
                                 (in->g4_estop_hard_lock == 0U) &&
                                 (in->g4_estop_reason != STOP_THERMAL_CRIT) &&
                                 rover_stopped && joy_ok && stick_centered &&
                                 !btn_estop_active && btn_rearm_rising;
  bool ignore_soft_g4_estop    = ((in->g4_estop_hard_lock == 0U) && ctx->rearm_grace_active) ||
                                 soft_g4_estop_clearable;

  if (btn_estop_active)
  {
    crit_reason = STOP_USER_BTN;
  }
  else if ((in->g4_estop_active != 0U) && !ignore_soft_g4_estop)
  {
    /* E-Stop frames remain ALWAYS effective even if G4 isolated (§6.2.4) */
    crit_reason    = (in->g4_estop_reason != STOP_NONE) ? in->g4_estop_reason : STOP_USER_BTN;
    crit_hard_lock = in->g4_estop_hard_lock;
  }
  else if (in->h7_vbat_crit != 0U)
  {
    crit_reason    = STOP_BATT_CRIT;
    crit_hard_lock = 1U;
  }
  else if (in->g4_diag_fresh && (in->g4_thermal_state == THERM_CRIT))
  {
    crit_reason = STOP_THERMAL_CRIT;
  }
  else if (in->g0_odom_fresh && ((in->mot_l_fault != 0U) || (in->mot_r_fault != 0U)))
  {
    crit_reason    = STOP_ACT_FAULT;
    crit_hard_lock = 1U;
  }
  else if (in->g0_odom_fresh && ((in->enc_l_fault != 0U) || (in->enc_r_fault != 0U)))
  {
    crit_reason    = STOP_ODOM_FAULT;
    crit_hard_lock = 1U;
  }
  else if (in->g0_odom_fresh && (in->motor_stall != 0U))
  {
    crit_reason    = STOP_STALL;
    crit_hard_lock = 1U;
  }
  else if (in->g0_odom_fresh && (in->g0_imu_fault != 0U) && (in->h7_imu_ok == 0U))
  {
    crit_reason    = STOP_DUAL_IMU;
    crit_hard_lock = 1U;
  }
  else if (ctx->ever_saw_g0 && !in->g0_odom_fresh)
  {
    crit_reason = STOP_COMM_LOST;
  }

  /* --- 3. Evaluate Category C non-critical faults & REQ-OPZ-05 (§7) --- */
  uint8_t fault_mask = 0U;
  uint8_t deg_fault_cnt = 0U;
  bool incompatible_fault = false;

  if (ctx->partner_isolated)
  {
    fault_mask |= FM_PARTNER_LOST;
    deg_fault_cnt++;
  }
  if (ctx->ever_saw_g0 && !in->g0_odom_fresh)
  {
    fault_mask |= FM_G0_ESP_LOST;
  }
  if (!joy_ok)
  {
    fault_mask |= FM_JOY_LOST;
  }

  /* IMU single-fault or cross-check mismatch (> 10 deg) */
  bool g0_imu_ok = in->g0_imu_fresh && (in->g0_imu_fault == 0U);
  bool h7_imu_ok = (in->h7_imu_ok != 0U);
  bool imu_mismatch = g0_imu_ok && h7_imu_ok &&
                      (abs_i16((int16_t)(in->pitch_g0_cdeg - in->pitch_h7_cdeg)) > ROVER_IMU_MISMATCH_CDEG);
  if ((g0_imu_ok != h7_imu_ok) || imu_mismatch)
  {
    deg_fault_cnt++;
  }

  /* Thermal warning (from G4 diag when fresh) */
  bool thermal_warn = in->g4_diag_fresh && (in->g4_thermal_state == THERM_WARN);
  if (thermal_warn)
  {
    fault_mask |= FM_THERMAL_ALERT;
    deg_fault_cnt++;
  }

  /* Battery low (from H7 Health) */
  if (in->h7_vbat_low != 0U)
  {
    fault_mask |= FM_BATTERY_LOW;
    deg_fault_cnt++;
  }

  /* Perception faults (partitions of isolated G4 do NOT count as extra fault, §6.3) */
  bool sonars_avail = (!ctx->partner_isolated) && (in->sonars_fresh != 0U);
  uint8_t bad_lat_sonars = 0U;
  bool front_sonar_fault = false;
  if (sonars_avail)
  {
    if (in->sonar_left_valid  == 0U) { bad_lat_sonars++; }
    if (in->sonar_right_valid == 0U) { bad_lat_sonars++; }
    if (in->sonar_front_valid == 0U) { front_sonar_fault = true; }
  }

  bool tof_ok = (in->tof_ok != 0U);
  if (!tof_ok || (in->h7_mag_ok == 0U))
  {
    fault_mask |= FM_TOF_MAG_FAULT;
  }
  if (sonars_avail && (front_sonar_fault || (bad_lat_sonars > 0U)))
  {
    fault_mask |= FM_SONAR_FAULT;
  }

  /* Incompatible perception combinations -> Safe Stop (§7 REQ-OPZ-05) */
  if ((!sonars_avail && !tof_ok) ||
      (sonars_avail && front_sonar_fault) ||
      (sonars_avail && (bad_lat_sonars >= 2U) && !tof_ok))
  {
    if (ctx->sys_mode != MODE_INIT)
    {
      incompatible_fault = true;
    }
  }
  else
  {
    if (!tof_ok && sonars_avail)
    {
      deg_fault_cnt++;
    }
    if (sonars_avail && (bad_lat_sonars == 1U))
    {
      deg_fault_cnt++;
    }
  }

  if (incompatible_fault && (crit_reason == STOP_NONE))
  {
    crit_reason = STOP_COMM_LOST;
  }

  /* --- 4. System Mode State Machine (§6.4) --- */
  if (crit_reason != STOP_NONE)
  {
    fault_mask |= FM_CRITICAL_FAULT;
    ctx->sys_mode = MODE_EMERGENCY;
    if (ctx->stop_reason == STOP_NONE)
    {
      ctx->stop_reason = crit_reason;
    }
    if (crit_hard_lock != 0U)
    {
      ctx->hard_lock = 1U;
    }
    ctx->escape_state = 0U;
    ctx->evade_cmd    = 0U;
  }
  else
  {
    switch (ctx->sys_mode)
    {
      case MODE_INIT:
        /* Transition out of INIT once basic H7 or G0/G4 readiness is present */
        if (in->g0_odom_fresh || in->g4_cons_fresh || in->joy_fresh)
        {
          ctx->sys_mode = (deg_fault_cnt > 0U) ? MODE_DEGRADED : MODE_NORMAL;
        }
        break;

      case MODE_NORMAL:
        if (deg_fault_cnt > 0U)
        {
          ctx->sys_mode         = MODE_DEGRADED;
          ctx->escape_state     = 0U;
          ctx->evade_cmd        = 0U;
          ctx->deg_clear_timing = 0U;
        }
        break;

      case MODE_DEGRADED:
        if (ctx->partner_isolated)
        {
          /* Partner recovery requires partner valid >= 1 s + stopped + BTN2 (§6.4) */
          if (in->g4_cons_fresh)
          {
            if (!ctx->partner_ok_timing)
            {
              ctx->partner_ok_timing   = 1U;
              ctx->partner_ok_start_ms = in->now_ms;
            }
            else if (((uint32_t)(in->now_ms - ctx->partner_ok_start_ms) >= H7_SUP_PARTNER_RECOVER_MS) &&
                     rover_stopped && btn_rearm_rising && (deg_fault_cnt <= 1U))
            {
              ctx->partner_isolated  = 0U;
              ctx->disagree_cnt      = 0U;
              ctx->partner_ok_timing = 0U;
              ctx->sys_mode          = MODE_NORMAL;
            }
          }
          else
          {
            ctx->partner_ok_timing = 0U;
          }
        }
        else
        {
          /* Reversible degraded causes auto-recover after >= 3 s clear (§6.4) */
          if (deg_fault_cnt == 0U)
          {
            if (!ctx->deg_clear_timing)
            {
              ctx->deg_clear_timing   = 1U;
              ctx->deg_clear_start_ms = in->now_ms;
            }
            else if ((uint32_t)(in->now_ms - ctx->deg_clear_start_ms) >= H7_SUP_DEG_AUTO_RECOVER_MS)
            {
              ctx->deg_clear_timing = 0U;
              ctx->sys_mode         = MODE_NORMAL;
            }
          }
          else
          {
            ctx->deg_clear_timing = 0U;
          }
        }
        break;

      case MODE_EMERGENCY:
        /* Exit EMERGENCY only if !hard_lock, stopped, joy_valid, centered, BTN2 (§6.4) */
        if ((ctx->hard_lock == 0U) && rover_stopped && joy_ok && stick_centered && btn_rearm_rising)
        {
          ctx->stop_reason          = STOP_NONE;
          ctx->sys_mode             = (deg_fault_cnt > 0U) ? MODE_DEGRADED : MODE_NORMAL;
          ctx->rearm_grace_active   = 1U;
          ctx->rearm_grace_until_ms = in->now_ms + H7_SUP_REARM_GRACE_MS;
        }
        break;

      default:
        ctx->sys_mode = MODE_EMERGENCY;
        break;
    }
  }

  /* --- 5. Compute H7 derating level (REQ-OPZ-05) --- */
  uint8_t derating_h7 = DERATE_NONE;
  if ((ctx->sys_mode == MODE_EMERGENCY) || (ctx->sys_mode == MODE_INIT))
  {
    derating_h7 = DERATE_STOP;
  }
  else if (deg_fault_cnt == 1U)
  {
    derating_h7 = DERATE_50;
  }
  else if (deg_fault_cnt >= 2U)
  {
    derating_h7 = DERATE_30;
  }

  /* --- 6. Compute H7 proposed maneuver, v_ref, w_ref (Category A) --- */
  uint8_t maneuver   = CMD_STOP;
  int16_t v_cmd      = 0;
  int16_t w_cmd      = 0;
  uint8_t en_motors  = 0U;
  uint8_t sm_brake   = 0U;

  if ((ctx->sys_mode == MODE_NORMAL) || (ctx->sys_mode == MODE_DEGRADED))
  {
    en_motors = 1U;

    /* Select active pitch source (G0 primary, H7 fallback if G0 IMU faulted) */
    int16_t pitch_cdeg = g0_imu_ok ? in->pitch_g0_cdeg : (h7_imu_ok ? in->pitch_h7_cdeg : 0);

    /* Sonar effective readings */
    uint16_t s_l = sonars_avail ? sonar_effective(in->sonar_left_valid,  in->sonar_left_cm)  : SONAR_NO_ECHO;
    uint16_t s_f = sonars_avail ? sonar_effective(in->sonar_front_valid, in->sonar_front_cm) : SONAR_NO_ECHO;
    uint16_t s_r = sonars_avail ? sonar_effective(in->sonar_right_valid, in->sonar_right_cm) : SONAR_NO_ECHO;
    uint16_t s_min = s_f;
    if (s_l < s_min) { s_min = s_l; }
    if (s_r < s_min) { s_min = s_r; }

    /* Compute raw joystick target with +/-5% deadzone (Opzione A, §2) */
    int16_t jx = (abs_i16(in->joy_x) <= ROVER_JOY_DEADZONE) ? 0 : in->joy_x;
    int16_t jy = (abs_i16(in->joy_y) <= ROVER_JOY_DEADZONE) ? 0 : in->joy_y;
    int16_t v_nom = (int16_t)(((int32_t)jy * H7_SUP_V_MAX_NOM_MMS) / 1000);
    int16_t w_nom = (int16_t)((-(int32_t)jx * H7_SUP_W_MAX_NOM_MRADS) / 1000);
    int16_t v_req = scale_derated(v_nom, derating_h7);
    int16_t w_req = scale_derated(w_nom, derating_h7);

    /* Start-inhibit hysteresis latch (REQ-OBB-12) */
    if (rover_stopped)
    {
      if ((s_f < ROVER_SONAR_STATIC_BRAKE_CM) || (tof_ok && (in->tof_front_cm < ROVER_TOF_START_INHIBIT_CM)))
      {
        ctx->start_inhibited = 1U;
      }
      else if ((s_f > ROVER_SONAR_START_RELEASE_CM) && (!tof_ok || (in->tof_front_cm >= ROVER_TOF_START_INHIBIT_CM)))
      {
        ctx->start_inhibited = 0U;
      }
    }
    else if (s_f > ROVER_SONAR_START_RELEASE_CM)
    {
      ctx->start_inhibited = 0U;
    }

    /* Highest-priority Category A protections: Pitch & ToF Cliff / 15 cm */
    if (pitch_cdeg > ROVER_PITCH_LIMIT_CDEG)
    {
      maneuver = CMD_STOP;
    }
    else if (pitch_cdeg < -ROVER_PITCH_LIMIT_CDEG)
    {
      maneuver = CMD_BRAKE_DOWNHILL;
      sm_brake = 1U;
    }
    else if (tof_ok && (in->tof_cliff != 0U))
    {
      maneuver = CMD_STOP;
    }
    else if (tof_ok && (in->tof_obs_15cm != 0U))
    {
      maneuver = CMD_REV_EVADE;
      v_cmd    = H7_SUP_REVERSE_EVADE_MMS;
      w_cmd    = 0;
    }
    else if (!joy_ok)
    {
      /* Fault 7: BLE controller lost -> smooth stop, NOT Emergency (§6.4) */
      maneuver = CMD_BRAKE_SMOOTH;
      sm_brake = 1U;
    }
    else if (ctx->sys_mode == MODE_DEGRADED)
    {
      /* Degraded mode (REQ-OBB-17): direct stop on obstacles, no autonomous maneuvers */
      if (sonars_avail && ((s_min < ROVER_SONAR_SIDE_FREE_CM) ||
                           ((v_req > 0) && (s_f < ROVER_SONAR_STATIC_BRAKE_CM))))
      {
        maneuver = CMD_BRAKE_SMOOTH;
        sm_brake = 1U;
      }
      else if (ctx->start_inhibited && (v_req > 0))
      {
        maneuver = (w_req != 0) ? CMD_DRIVE_MANUAL : CMD_STOP;
        v_cmd    = 0;
        w_cmd    = w_req;
      }
      else if ((v_req == 0) && (w_req == 0))
      {
        maneuver = CMD_STOP;
      }
      else
      {
        maneuver = CMD_DRIVE_MANUAL;
        v_cmd    = v_req;
        w_cmd    = w_req;
      }
    }
    else
    {
      /* NORMAL mode: sudden <70 cm (REQ-OBB-11), moving 1.5-3.0 m (REQ-OBB-14),
       * static front <150 cm (REQ-OBB-10/12), manual drive */
      bool any_under_70 = sonars_avail && (s_min < ROVER_SONAR_EMERG_CM);
      bool sudden_edge  = any_under_70 && (ctx->prev_any_under_70 == 0U);
      ctx->prev_any_under_70 = any_under_70 ? 1U : 0U;

      /* Trigger sudden-obstacle escape only on rising edge when not already rotating */
      if (sudden_edge && (ctx->escape_state == 0U))
      {
        ctx->escape_state = 1U;
        ctx->evade_cmd    = 0U;
      }

      if (ctx->escape_state == 1U)
      {
        maneuver = CMD_BRAKE_EMERG;
        if (rover_stopped)
        {
          bool left_free  = (s_l >= ROVER_SONAR_SIDE_FREE_CM);
          bool right_free = (s_r >= ROVER_SONAR_SIDE_FREE_CM);
          if (left_free && right_free)
          {
            ctx->escape_toggle ^= 1U;
            ctx->escape_state   = ctx->escape_toggle ? 2U : 3U;
            ctx->escape_timer_ms = 0U;
          }
          else if (left_free)
          {
            ctx->escape_state    = 2U;
            ctx->escape_timer_ms = 0U;
          }
          else if (right_free)
          {
            ctx->escape_state    = 3U;
            ctx->escape_timer_ms = 0U;
          }
          else
          {
            /* Neither side free -> remain stopped */
            ctx->escape_state = 0U;
            maneuver = CMD_STOP;
          }
        }
      }
      else if ((ctx->escape_state == 2U) || (ctx->escape_state == 3U))
      {
        ctx->escape_timer_ms += H7_SUP_STEP_MS;
        if (ctx->escape_timer_ms >= H7_SUP_ESCAPE_DURATION_MS)
        {
          ctx->escape_state = 0U;
          maneuver = CMD_STOP;
        }
        else
        {
          maneuver = (ctx->escape_state == 2U) ? CMD_ROT_ESC_L : CMD_ROT_ESC_R;
          v_cmd    = 0;
          w_cmd    = (ctx->escape_state == 2U) ? H7_SUP_ESCAPE_W_MRADS : -H7_SUP_ESCAPE_W_MRADS;
        }
      }
      else
      {
        /* Update moving-obstacle TDM detector (REQ-OBB-14) */
        if (sonars_avail)
        {
          if (ctx->evade_cmd != 0U)
          {
            /* Override: any sonar < 75 cm -> immediate hard stop */
            if (s_min < ROVER_SONAR_HARD_STOP_CM)
            {
              ctx->evade_cmd    = 0U;
              ctx->mov_first_id = 0U;
              maneuver          = CMD_BRAKE_EMERG;
            }
            else
            {
              uint16_t d1 = sonar_by_id(ctx->mov_first_id,  s_l, s_f, s_r);
              uint16_t d2 = sonar_by_id(ctx->mov_second_id, s_l, s_f, s_r);
              bool clear  = (d1 > ROVER_SONAR_MOV_MAX_CM) &&
                            (d2 > ROVER_SONAR_MOV_MAX_CM) &&
                            (s_f > ROVER_SONAR_MOV_MAX_CM);
              bool timed_out = ((uint32_t)(in->now_ms - ctx->evade_start_tick) >= H7_SUP_EVADE_MAX_MS);
              if (clear || timed_out)
              {
                ctx->evade_cmd    = 0U;
                ctx->mov_first_id = 0U;
              }
            }
          }
          else
          {
            uint8_t hit = 0U;
            if (in_mov_band(s_l))      { hit = 1U; }
            else if (in_mov_band(s_f)) { hit = 2U; }
            else if (in_mov_band(s_r)) { hit = 3U; }

            if (ctx->mov_first_id == 0U)
            {
              if (hit != 0U)
              {
                ctx->mov_first_id   = hit;
                ctx->mov_first_tick = in->now_ms;
              }
            }
            else
            {
              uint32_t dt = (uint32_t)(in->now_ms - ctx->mov_first_tick);
              if (dt > ROVER_MOV_OBS_MAX_MS)
              {
                ctx->mov_first_id = hit;
                ctx->mov_first_tick = in->now_ms;
              }
              else if ((hit != 0U) && (hit != ctx->mov_first_id) && (dt >= ROVER_MOV_OBS_MIN_MS))
              {
                ctx->mov_second_id    = hit;
                ctx->evade_cmd        = select_evade_cmd(ctx->mov_first_id, hit);
                ctx->evade_start_tick = in->now_ms;
              }
            }
          }
        }

        if (maneuver == CMD_BRAKE_EMERG)
        {
          /* Already triggered < 75 cm override above */
        }
        else if (ctx->evade_cmd != 0U)
        {
          maneuver = ctx->evade_cmd;
          v_cmd    = (v_req > 0) ? (int16_t)(v_req / 2) : 0;
          w_cmd    = (ctx->evade_cmd == CMD_EVADE_L) ? H7_SUP_EVADE_W_MRADS : -H7_SUP_EVADE_W_MRADS;
        }
        else if ((v_req > 0) && (s_f < ROVER_SONAR_STATIC_BRAKE_CM))
        {
          /* Static front obstacle < 150 cm (REQ-OBB-10) */
          maneuver = CMD_BRAKE_SMOOTH;
          sm_brake = 1U;
        }
        else if (ctx->start_inhibited && (v_req > 0))
        {
          /* Start inhibit (REQ-OBB-12): block forward, allow turn/reverse */
          maneuver = (w_req != 0) ? CMD_DRIVE_MANUAL : CMD_STOP;
          v_cmd    = 0;
          w_cmd    = w_req;
        }
        else if ((v_req == 0) && (w_req == 0))
        {
          maneuver = CMD_STOP;
        }
        else
        {
          maneuver = CMD_DRIVE_MANUAL;
          v_cmd    = v_req;
          w_cmd    = w_req;
        }
      }
    }
  }

  /* --- 7. Distributed Consensus H7 <-> G4 (§6.2) --- */
  uint8_t final_derating = derating_h7;
  if (!ctx->partner_isolated && in->g4_cons_fresh)
  {
    /* Safety veto: non-isolated partner declaring EMERGENCY wins */
    if ((in->g4_sys_mode == MODE_EMERGENCY) && (ctx->sys_mode != MODE_EMERGENCY))
    {
      ctx->sys_mode    = MODE_EMERGENCY;
      ctx->stop_reason = STOP_COMM_LOST;
      final_derating   = DERATE_STOP;
      maneuver         = CMD_STOP;
      v_cmd            = 0;
      w_cmd            = 0;
      en_motors        = 0U;
    }
    else
    {
      if (in->g4_derating_lvl > final_derating)
      {
        final_derating = in->g4_derating_lvl;
        if (final_derating == DERATE_STOP)
        {
          v_cmd    = 0;
          w_cmd    = 0;
          maneuver = CMD_STOP;
        }
      }

      /* Compare proposals (50 mm/s, 200 mrad/s tolerance) */
      bool agree = (in->g4_maneuver_cmd == maneuver) &&
                   (abs_i16((int16_t)(v_cmd - in->g4_v_prop)) <= ROVER_CONSENSUS_V_TOL_MMS) &&
                   (abs_i16((int16_t)(w_cmd - in->g4_w_prop)) <= ROVER_CONSENSUS_W_TOL_MRADS);
      if (agree)
      {
        ctx->disagree_cnt = 0U;
      }
      else
      {
        out->consensus_disagree = 1U;
        if (ctx->disagree_cnt < 255U)
        {
          ctx->disagree_cnt++;
        }
        /* After 10 consecutive cycles (200 ms), H7 isolates G4 -> DEGRADED */
        if (ctx->disagree_cnt >= ROVER_CONSENSUS_MAX_DISAGREE)
        {
          ctx->partner_isolated = 1U;
          fault_mask |= FM_PARTNER_LOST;
          if (ctx->sys_mode == MODE_NORMAL)
          {
            ctx->sys_mode = MODE_DEGRADED;
            if (final_derating < DERATE_50)
            {
              final_derating = DERATE_50;
            }
          }
        }
      }
    }
  }

  /* --- 8. Populate outputs --- */
  out->sys_mode         = ctx->sys_mode;
  out->derating_lvl     = final_derating;
  out->maneuver_cmd     = (ctx->sys_mode == MODE_EMERGENCY) ? CMD_STOP : maneuver;
  out->v_ref            = (ctx->sys_mode == MODE_EMERGENCY) ? 0 : v_cmd;
  out->w_ref            = (ctx->sys_mode == MODE_EMERGENCY) ? 0 : w_cmd;
  out->enable_motors    = ((ctx->sys_mode == MODE_NORMAL) || (ctx->sys_mode == MODE_DEGRADED)) ? en_motors : 0U;
  out->smooth_brake     = sm_brake;
  out->fault_mask       = fault_mask;
  out->emit_estop       = (ctx->sys_mode == MODE_EMERGENCY) ? 1U : 0U;
  out->stop_reason      = ctx->stop_reason;
  out->hard_lock        = ctx->hard_lock;
  out->partner_isolated = ctx->partner_isolated;
  out->mode_changed     = (ctx->sys_mode != prev_mode) ? 1U : 0U;
}

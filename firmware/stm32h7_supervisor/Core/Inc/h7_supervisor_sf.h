/**
 * @file    h7_supervisor_sf.h
 * @brief   Stateflow-compatible I/O contract and Primary Supervisor engine
 *          for STM32H725IGT6 (ICD v5.0 sections 2, 6, 7).
 *          Pure portable C99 with zero HAL/FreeRTOS dependencies so it maps
 *          1:1 to MATLAB/Simulink Simulink.Bus / Embedded Coder output.
 * @author  Team ConFiG
 * @date    2026-12-18
 *
 * @note    Manually written reference implementation (to be replaced or
 *          verified against MATLAB/Stateflow Embedded Coder model H7_Supervisor).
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

#ifndef H7_SUPERVISOR_SF_H
#define H7_SUPERVISOR_SF_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include <stdint.h>
#include <stdbool.h>
#include "rover_protocol.h"

/* Kinematic & maneuver constants (ICD v5.0 section 2) -----------------------*/
#define H7_SUP_STEP_MS                (20U)    /**< Nominal step period [ms] */
#define H7_SUP_V_MAX_NOM_MMS          (500)    /**< Nominal max linear speed [mm/s] */
#define H7_SUP_W_MAX_NOM_MRADS        (3000)   /**< Nominal max angular speed [mrad/s] */
#define H7_SUP_STOPPED_SPEED_MMS      (10)     /**< Standstill speed threshold [mm/s] */
#define H7_SUP_ESCAPE_W_MRADS         (1000)   /**< Escape turn rate (~1 rad/s) */
#define H7_SUP_ESCAPE_DURATION_MS     (1050U)  /**< ~60 deg (1.05 rad) at 1.0 rad/s */
#define H7_SUP_EVADE_W_MRADS          (1200)   /**< Moving-obstacle steer rate [mrad/s] */
#define H7_SUP_EVADE_MAX_MS           (1500U)  /**< Max moving-obstacle steer duration [ms] */
#define H7_SUP_REVERSE_EVADE_MMS      (-120)   /**< ToF < 15 cm reverse speed [mm/s] */
#define H7_SUP_DEG_AUTO_RECOVER_MS    (3000U)  /**< Reversible degraded recovery time [ms] */
#define H7_SUP_PARTNER_RECOVER_MS     (1000U)  /**< Partner healthy dwell before BTN2 [ms] */
#define H7_SUP_REARM_GRACE_MS         (60U)    /**< Grace window for G4 0x00A to stop on BTN2 [ms] */

/* Exported types (1:1 with models_aes/h7_supervisor_init_bus.m) -------------*/

/** @brief All inputs consumed by one 20 ms H7_Supervisor step. */
typedef struct {
  uint32_t now_ms;

  /* Joystick 8BitDo BLE (0x40B) */
  uint8_t  joy_fresh;
  uint8_t  joy_valid;
  int16_t  joy_x;                 /**< -1000..+1000 */
  int16_t  joy_y;                 /**< -1000..+1000 */
  uint8_t  btn_estop;
  uint8_t  btn_rearm;

  /* Partner G4 Consensus & E-Stop (0x10A, 0x00A, 0x50A) */
  uint8_t  g4_cons_fresh;
  uint8_t  g4_sys_mode;
  uint8_t  g4_derating_lvl;
  uint8_t  g4_maneuver_cmd;
  int16_t  g4_v_prop;
  int16_t  g4_w_prop;
  uint8_t  g4_estop_active;       /**< Latched/recent 0x00A received */
  uint8_t  g4_estop_reason;
  uint8_t  g4_estop_hard_lock;
  uint8_t  g4_diag_fresh;
  uint8_t  g4_thermal_state;      /**< ThermalState_t */

  /* Sonars HC-SR04 TDM from G4 (0x412) */
  uint8_t  sonars_fresh;
  uint16_t sonar_left_cm;
  uint16_t sonar_front_cm;
  uint16_t sonar_right_cm;
  uint8_t  sonar_left_valid;
  uint8_t  sonar_front_valid;
  uint8_t  sonar_right_valid;

  /* G0 Odometry & IMU via ESP32 (0x30C, 0x314) */
  uint8_t  g0_odom_fresh;
  int16_t  v_l_meas;              /**< [mm/s] */
  int16_t  v_r_meas;              /**< [mm/s] */
  uint8_t  mot_l_fault;
  uint8_t  mot_r_fault;
  uint8_t  enc_l_fault;
  uint8_t  enc_r_fault;
  uint8_t  g0_imu_fault;
  uint8_t  motor_stall;
  uint8_t  g0_imu_fresh;
  int16_t  pitch_g0_cdeg;         /**< [0.01 deg] */

  /* Local H7 Sensors (MEMS, ToF, Battery) */
  uint8_t  h7_imu_ok;
  int16_t  pitch_h7_cdeg;         /**< [0.01 deg] */
  uint8_t  h7_mag_ok;
  uint8_t  tof_ok;
  uint8_t  tof_front_cm;          /**< 255 = out of range */
  uint8_t  tof_cliff;
  uint8_t  tof_obs_15cm;
  uint8_t  h7_vbat_low;
  uint8_t  h7_vbat_crit;
} H7_Supervisor_In_t;

/** @brief Outputs produced by one 20 ms H7_Supervisor step. */
typedef struct {
  uint8_t  sys_mode;              /**< SystemMode_t */
  uint8_t  derating_lvl;          /**< DeratingLevel_t */
  uint8_t  maneuver_cmd;          /**< ManeuverCmd_t */
  int16_t  v_ref;                 /**< Final linear speed command [mm/s] */
  int16_t  w_ref;                 /**< Final angular speed command [mrad/s] */
  uint8_t  enable_motors;         /**< act_flags.b0 */
  uint8_t  smooth_brake;          /**< act_flags.b1 */
  uint8_t  fault_mask;            /**< Sup_FaultMask bitfield for 0x109 */

  /* Emergency & event triggers for FreeRTOS tasks */
  uint8_t  emit_estop;            /**< 1 while SYS_MODE_EMERGENCY active */
  uint8_t  stop_reason;           /**< StopReason_t */
  uint8_t  hard_lock;             /**< estop_flags.b0 */
  uint8_t  partner_isolated;      /**< 1 if G4 isolated by timeout or disagreement */
  uint8_t  consensus_disagree;    /**< 1 on any cycle where H7 != G4 proposal */
  uint8_t  mode_changed;          /**< 1 on cycle where sys_mode transitioned */
} H7_Supervisor_Out_t;

/** @brief Persistent state memory for H7_Supervisor (matches Stateflow DWork). */
typedef struct {
  uint8_t  sys_mode;
  uint8_t  stop_reason;
  uint8_t  hard_lock;
  uint8_t  partner_isolated;
  uint8_t  ever_saw_g4;
  uint8_t  ever_saw_g0;
  uint8_t  disagree_cnt;
  uint8_t  prev_btn_rearm;

  /* Start-inhibit hysteresis latch (REQ-OBB-12: <150 cm in, >160 cm out) */
  uint8_t  start_inhibited;

  /* Sudden obstacle < 70 cm edge & escape rotation (REQ-OBB-11) */
  uint8_t  prev_any_under_70;
  uint8_t  escape_state;          /**< 0=idle, 1=braking, 2=rotating_L, 3=rotating_R */
  uint32_t escape_timer_ms;
  uint8_t  escape_toggle;         /**< Pseudo-random L/R tie-breaker */

  /* Moving obstacle 1.5-3.0 m TDM tracker (REQ-OBB-14) */
  uint8_t  mov_first_id;          /**< 0=none, 1=L, 2=F, 3=R */
  uint32_t mov_first_tick;
  uint8_t  mov_second_id;         /**< 0=none, 1=L, 2=F, 3=R */
  uint8_t  evade_cmd;             /**< 0=none, CMD_EVADE_LEFT or CMD_EVADE_RIGHT */
  uint32_t evade_start_tick;

  /* Recovery dwell & Rearm grace timers (§6.4) */
  uint32_t deg_clear_start_ms;
  uint8_t  deg_clear_timing;
  uint32_t partner_ok_start_ms;
  uint8_t  partner_ok_timing;
  uint32_t rearm_grace_until_ms;
  uint8_t  rearm_grace_active;
} H7_Supervisor_Ctx_t;

/* Exported functions --------------------------------------------------------*/

/**
 * @brief Reset H7_Supervisor persistent state to SYS_MODE_INIT.
 * @param ctx Pointer to supervisor context.
 */
void H7_Supervisor_Init(H7_Supervisor_Ctx_t *ctx);

/**
 * @brief Execute one 20 ms supervisory decision step (ICD v5.0 §§2, 6, 7).
 * @param ctx Pointer to persistent supervisor context.
 * @param in  Pointer to current sensor/CAN input snapshot.
 * @param out Pointer to output commands and status flags.
 */
void H7_Supervisor_Step(H7_Supervisor_Ctx_t *ctx,
                        const H7_Supervisor_In_t *in,
                        H7_Supervisor_Out_t *out);

#ifdef __cplusplus
}
#endif

#endif /* H7_SUPERVISOR_SF_H */

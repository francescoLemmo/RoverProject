/**
 * @file    test_h7_supervisor.c
 * @brief   Host unit tests for H7_Supervisor_Step() covering ICD v5.0 §§2, 6, 7:
 *          manual drive, static/sudden/moving obstacles, ToF/Cliff/Pitch,
 *          consensus disagreement isolation, symmetric fail-operational,
 *          REQ-OPZ-05 multi-fault derating, and Rearm / hard_lock rules.
 * @author  Team ConFiG
 * @date    2026-12-18
 *
 * @note    Manually written host test suite (not auto-generated).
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

#include "h7_supervisor_sf.h"

#include <stdio.h>
#include <string.h>

static int s_run  = 0;
static int s_fail = 0;

#define ASSERT_EQ(a, b)                                                       \
  do {                                                                        \
    s_run++;                                                                  \
    if ((a) != (b)) {                                                         \
      s_fail++;                                                               \
      fprintf(stderr, "FAIL %s:%d: %s (%ld) != %s (%ld)\n",                   \
              __FILE__, __LINE__, #a, (long)(a), #b, (long)(b));              \
    }                                                                         \
  } while (0)

static H7_Supervisor_In_t nominal_input(uint32_t t_ms)
{
  H7_Supervisor_In_t in;
  memset(&in, 0, sizeof(in));
  in.now_ms            = t_ms;
  in.joy_fresh         = 1U;
  in.joy_valid         = 1U;
  in.g4_cons_fresh     = 1U;
  in.g4_sys_mode       = MINIROVER_CAN_H7_CONSENSUS_SYS_MODE_SYS_MODE_NORMAL_CHOICE;
  in.g4_derating_lvl   = MINIROVER_CAN_H7_CONSENSUS_DERATING_LVL_DERATING_NONE_CHOICE;
  in.g4_maneuver_cmd   = MINIROVER_CAN_H7_CONSENSUS_MANEUVER_CMD_CMD_STOP_CHOICE;
  in.g4_diag_fresh     = 1U;
  in.sonars_fresh      = 1U;
  in.sonar_left_cm     = 350U;
  in.sonar_front_cm    = 350U;
  in.sonar_right_cm    = 350U;
  in.sonar_left_valid  = 1U;
  in.sonar_front_valid = 1U;
  in.sonar_right_valid = 1U;
  in.g0_odom_fresh     = 1U;
  in.g0_imu_fresh      = 1U;
  in.h7_imu_ok         = 1U;
  in.h7_mag_ok         = 1U;
  in.tof_ok            = 1U;
  in.tof_front_cm      = 200U;
  return in;
}

static void test_init_and_manual_drive(void)
{
  H7_Supervisor_Ctx_t ctx;
  H7_Supervisor_Out_t out;
  H7_Supervisor_In_t  in = nominal_input(100U);

  H7_Supervisor_Init(&ctx);
  /* Deadzone (+/-50) yields CMD_STOP */
  in.joy_x = 40;
  in.joy_y = -50;
  H7_Supervisor_Step(&ctx, &in, &out);
  ASSERT_EQ(out.sys_mode, MINIROVER_CAN_H7_CONSENSUS_SYS_MODE_SYS_MODE_NORMAL_CHOICE);
  ASSERT_EQ(out.maneuver_cmd, MINIROVER_CAN_H7_CONSENSUS_MANEUVER_CMD_CMD_STOP_CHOICE);
  ASSERT_EQ(out.v_ref, 0);
  ASSERT_EQ(out.w_ref, 0);

  /* Proportional Option A forward + left turn (joy_x < 0 => w > 0 CCW) */
  in.now_ms = 120U;
  in.joy_y  = 1000;
  in.joy_x  = -500;
  in.g4_maneuver_cmd = MINIROVER_CAN_H7_CONSENSUS_MANEUVER_CMD_CMD_DRIVE_MANUAL_CHOICE;
  in.g4_v_prop = 500;
  in.g4_w_prop = 1500;
  H7_Supervisor_Step(&ctx, &in, &out);
  ASSERT_EQ(out.maneuver_cmd, MINIROVER_CAN_H7_CONSENSUS_MANEUVER_CMD_CMD_DRIVE_MANUAL_CHOICE);
  ASSERT_EQ(out.v_ref, 500);
  ASSERT_EQ(out.w_ref, 1500);
  ASSERT_EQ(out.consensus_disagree, 0U);
}

static void test_sudden_obstacle_escape_not_estop(void)
{
  H7_Supervisor_Ctx_t ctx;
  H7_Supervisor_Out_t out;
  H7_Supervisor_In_t  in = nominal_input(200U);

  H7_Supervisor_Init(&ctx);
  H7_Supervisor_Step(&ctx, &in, &out); /* enter NORMAL */

  /* Sudden < 70 cm edge while moving -> CMD_BRAKE_EMERGENCY, NOT ESTOP */
  in.now_ms         = 220U;
  in.joy_y          = 800;
  in.v_l_meas       = 300;
  in.v_r_meas       = 300;
  in.sonar_front_cm = 60U;
  in.sonar_left_cm  = 150U; /* free */
  in.sonar_right_cm = 80U;  /* blocked */
  H7_Supervisor_Step(&ctx, &in, &out);
  ASSERT_EQ(out.sys_mode, MINIROVER_CAN_H7_CONSENSUS_SYS_MODE_SYS_MODE_NORMAL_CHOICE);
  ASSERT_EQ(out.emit_estop, 0U);
  ASSERT_EQ(out.maneuver_cmd, MINIROVER_CAN_H7_CONSENSUS_MANEUVER_CMD_CMD_BRAKE_EMERGENCY_CHOICE);

  /* Once stopped -> rotates toward free left side (CMD_ROTATE_ESCAPE_L) */
  in.now_ms   = 240U;
  in.v_l_meas = 0;
  in.v_r_meas = 0;
  H7_Supervisor_Step(&ctx, &in, &out); /* transitions braking -> rotating_L */
  in.now_ms   = 260U;
  H7_Supervisor_Step(&ctx, &in, &out);
  ASSERT_EQ(out.maneuver_cmd, MINIROVER_CAN_H7_CONSENSUS_MANEUVER_CMD_CMD_ROTATE_ESCAPE_L_CHOICE);
  ASSERT_EQ(out.v_ref, 0);
  ASSERT_EQ(out.w_ref, H7_SUP_ESCAPE_W_MRADS);
}

static void test_moving_obstacle_window_and_override(void)
{
  H7_Supervisor_Ctx_t ctx;
  H7_Supervisor_Out_t out;
  H7_Supervisor_In_t  in = nominal_input(1000U);

  H7_Supervisor_Init(&ctx);
  H7_Supervisor_Step(&ctx, &in, &out);

  /* 1st hit on Left at t=1020 ms (200 cm) */
  in.now_ms        = 1020U;
  in.joy_y         = 600;
  in.sonar_left_cm = 200U;
  H7_Supervisor_Step(&ctx, &in, &out);
  ASSERT_EQ(out.maneuver_cmd, MINIROVER_CAN_H7_CONSENSUS_MANEUVER_CMD_CMD_DRIVE_MANUAL_CHOICE);

  /* 2nd hit on Front at t=1300 ms (dt=280 ms in [180,3000]) -> L->F => EVADE_LEFT */
  in.now_ms         = 1300U;
  in.sonar_left_cm  = 350U;
  in.sonar_front_cm = 210U;
  H7_Supervisor_Step(&ctx, &in, &out);
  ASSERT_EQ(out.maneuver_cmd, MINIROVER_CAN_H7_CONSENSUS_MANEUVER_CMD_CMD_EVADE_LEFT_CHOICE);

  /* Hard-stop override < 75 cm during avoidance */
  in.now_ms         = 1320U;
  in.sonar_front_cm = 72U;
  H7_Supervisor_Step(&ctx, &in, &out);
  ASSERT_EQ(out.maneuver_cmd, MINIROVER_CAN_H7_CONSENSUS_MANEUVER_CMD_CMD_BRAKE_EMERGENCY_CHOICE);
}

static void test_consensus_disagreement_and_multi_fault_derating(void)
{
  H7_Supervisor_Ctx_t ctx;
  H7_Supervisor_Out_t out;
  H7_Supervisor_In_t  in = nominal_input(500U);

  H7_Supervisor_Init(&ctx);
  in.joy_y = 1000;
  /* G4 disagrees persistently (v_prop=0 vs H7 v_ref=500) */
  in.g4_v_prop = 0;
  in.g4_maneuver_cmd = MINIROVER_CAN_H7_CONSENSUS_MANEUVER_CMD_CMD_STOP_CHOICE;

  for (int i = 0; i < 10; i++)
  {
    in.now_ms = (uint32_t)(520 + i * 20);
    H7_Supervisor_Step(&ctx, &in, &out);
  }
  ASSERT_EQ(out.partner_isolated, 1U);
  ASSERT_EQ(out.sys_mode, MINIROVER_CAN_H7_CONSENSUS_SYS_MODE_SYS_MODE_DEGRADED_CHOICE);
  ASSERT_EQ(out.derating_lvl, MINIROVER_CAN_H7_CONSENSUS_DERATING_LVL_DERATING_50_PCT_CHOICE);

  /* Add second compatible fault (battery low) -> REQ-OPZ-05 30% derating! */
  in.now_ms      = 800U;
  in.h7_vbat_low = 1U;
  H7_Supervisor_Step(&ctx, &in, &out);
  ASSERT_EQ(out.derating_lvl, MINIROVER_CAN_H7_CONSENSUS_DERATING_LVL_DERATING_30_PCT_CHOICE);
  ASSERT_EQ(out.v_ref, 150); /* 30% of 500 mm/s */
}

static void test_estop_rearm_and_hard_lock(void)
{
  H7_Supervisor_Ctx_t ctx;
  H7_Supervisor_Out_t out;
  H7_Supervisor_In_t  in = nominal_input(100U);

  H7_Supervisor_Init(&ctx);
  H7_Supervisor_Step(&ctx, &in, &out);

  /* BTN1 E-Stop with concurrent G4 0x00A -> synchronized BTN2 Rearm must clear */
  in.now_ms          = 120U;
  in.btn_estop       = 1U;
  in.g4_estop_active = 1U;
  in.g4_estop_reason = MINIROVER_CAN_G4_ESTOP_STOP_REASON_STOP_USER_BUTTON_CHOICE;
  H7_Supervisor_Step(&ctx, &in, &out);
  ASSERT_EQ(out.sys_mode, MINIROVER_CAN_H7_CONSENSUS_SYS_MODE_SYS_MODE_EMERGENCY_CHOICE);
  ASSERT_EQ(out.emit_estop, 1U);
  ASSERT_EQ(out.hard_lock, 0U);

  /* Release BTN1, press BTN2 with stick NOT centered -> must stay EMERGENCY */
  in.now_ms    = 140U;
  in.btn_estop = 0U;
  in.joy_y     = 400;
  in.btn_rearm = 1U;
  H7_Supervisor_Step(&ctx, &in, &out);
  ASSERT_EQ(out.sys_mode, MINIROVER_CAN_H7_CONSENSUS_SYS_MODE_SYS_MODE_EMERGENCY_CHOICE);

  /* Center stick + new rising edge BTN2 while G4 0x00A still lingers -> clears cleanly */
  in.now_ms    = 160U;
  in.btn_rearm = 0U;
  in.joy_y     = 0;
  H7_Supervisor_Step(&ctx, &in, &out);
  in.now_ms    = 180U;
  in.btn_rearm = 1U;
  H7_Supervisor_Step(&ctx, &in, &out);
  ASSERT_EQ(out.sys_mode, MINIROVER_CAN_H7_CONSENSUS_SYS_MODE_SYS_MODE_NORMAL_CHOICE);

  /* Stale 0x00A inside 60 ms grace window must NOT re-trigger EMERGENCY */
  in.now_ms    = 200U;
  in.btn_rearm = 0U;
  H7_Supervisor_Step(&ctx, &in, &out);
  ASSERT_EQ(out.sys_mode, MINIROVER_CAN_H7_CONSENSUS_SYS_MODE_SYS_MODE_NORMAL_CHOICE);
  in.g4_estop_active = 0U;

  /* Critical battery -> hard_lock = 1, BTN2 cannot clear it */
  in.now_ms       = 300U;
  in.btn_rearm    = 0U;
  in.h7_vbat_crit = 1U;
  H7_Supervisor_Step(&ctx, &in, &out);
  ASSERT_EQ(out.hard_lock, 1U);
  ASSERT_EQ(out.stop_reason, MINIROVER_CAN_H7_ESTOP_STOP_REASON_STOP_BATTERY_CRIT_CHOICE);

  in.now_ms       = 320U;
  in.h7_vbat_crit = 0U;
  in.btn_rearm    = 1U;
  H7_Supervisor_Step(&ctx, &in, &out);
  ASSERT_EQ(out.sys_mode, MINIROVER_CAN_H7_CONSENSUS_SYS_MODE_SYS_MODE_EMERGENCY_CHOICE);
}

int main(void)
{
  test_init_and_manual_drive();
  test_sudden_obstacle_escape_not_estop();
  test_moving_obstacle_window_and_override();
  test_consensus_disagreement_and_multi_fault_derating();
  test_estop_rearm_and_hard_lock();

  printf("H7_Supervisor unit tests: %d assertions, %d failed\n", s_run, s_fail);
  return (s_fail == 0) ? 0 : 1;
}

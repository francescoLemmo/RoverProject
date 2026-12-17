/**
 * @file    test_rover_protocol.c
 * @brief   Host unit tests for firmware/common ICD v5.0 CAN (cantools),
 *          end-to-end CRC-8, sequence counter, and 14-byte UART bridge modules.
 * @author  Team MiniRover (RTSA / EDC / AES)
 * @date    2026-12-17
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

#include "rover_protocol.h"
#include "uart_bridge.h"

#include <stdio.h>
#include <string.h>

static int s_tests_run = 0;
static int s_tests_failed = 0;

#define ASSERT_TRUE(cond)                                                     \
    do {                                                                      \
        s_tests_run++;                                                        \
        if (!(cond)) {                                                        \
            s_tests_failed++;                                                 \
            fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);   \
        }                                                                     \
    } while (0)

#define ASSERT_EQ(actual, expected)                                           \
    do {                                                                      \
        s_tests_run++;                                                        \
        if ((actual) != (expected)) {                                         \
            s_tests_failed++;                                                 \
            fprintf(stderr, "FAIL %s:%d: %s (%ld) != %s (%ld)\n",             \
                    __FILE__, __LINE__,                                       \
                    #actual, (long)(actual),                                  \
                    #expected, (long)(expected));                             \
        }                                                                     \
    } while (0)

static void test_crc8_vectors(void)
{
    static const uint8_t check_vec[9] = {'1', '2', '3', '4', '5', '6', '7', '8', '9'};
    static const uint8_t sample[4] = {0x12U, 0x34U, 0x56U, 0x78U};

    /* Standard CRC-8-CCITT (poly 0x07, init 0x00) check value for "123456789" is 0xF4. */
    ASSERT_EQ(rover_crc8_update(ROVER_CRC8_INIT, check_vec, (uint8_t)sizeof(check_vec)), 0xF4U);
    ASSERT_EQ(rover_crc8_update(ROVER_CRC8_INIT, NULL, 0U), ROVER_CRC8_INIT);

    /* Full 16-bit CAN ID must be covered: same low byte (0x09) across classes must differ. */
    uint8_t crc_estop = rover_crc8_can_compute(MINIROVER_CAN_H7_ESTOP_FRAME_ID, sample, 3U);
    uint8_t crc_cons  = rover_crc8_can_compute(MINIROVER_CAN_H7_CONSENSUS_FRAME_ID, sample, 3U);
    uint8_t crc_act_h7 = rover_crc8_can_compute(MINIROVER_CAN_H7_ACTUATION_CMD_FRAME_ID, sample, 3U);
    uint8_t crc_act_g4 = rover_crc8_can_compute(MINIROVER_CAN_G4_ACTUATION_CMD_FRAME_ID, sample, 3U);

    ASSERT_TRUE(crc_estop != crc_cons);
    ASSERT_TRUE(crc_cons != crc_act_h7);
    ASSERT_TRUE(crc_act_h7 != crc_act_g4);
}

static void test_sequence_freshness(void)
{
    ASSERT_TRUE(!rover_seq_is_fresh(10U, 10U));  /* duplicate / frozen */
    ASSERT_TRUE(rover_seq_is_fresh(11U, 10U));   /* normal +1 */
    ASSERT_TRUE(rover_seq_is_fresh(0U, 255U));   /* wrap-around +1 */
    ASSERT_TRUE(rover_seq_is_fresh(2U, 250U));   /* wrap-around +8 (lost frames) */
    ASSERT_TRUE(rover_seq_is_fresh(127U, 0U));   /* upper bound of fresh window */
    ASSERT_TRUE(!rover_seq_is_fresh(128U, 0U));  /* outside fresh window */
    ASSERT_TRUE(!rover_seq_is_fresh(9U, 10U));   /* backward / out-of-order */
}

static void test_can_v5_roundtrips(void)
{
    uint8_t buf[CAN_MAX_DLC];

    /* 0x009 CAN_H7_ESTOP (4 B) */
    {
        struct minirover_can_h7_estop_t tx = {0};
        struct minirover_can_h7_estop_t rx = {0};
        tx.stop_reason = MINIROVER_CAN_H7_ESTOP_STOP_REASON_STOP_BATTERY_CRIT_CHOICE;
        tx.hard_lock   = 1U;
        tx.seq_cnt     = 42U;

        ASSERT_EQ(minirover_can_h7_estop_pack(buf, &tx, sizeof(buf)),
                  (int)MINIROVER_CAN_H7_ESTOP_LENGTH);
        buf[MINIROVER_CAN_H7_ESTOP_LENGTH - 1U] = rover_crc8_can_compute(
            MINIROVER_CAN_H7_ESTOP_FRAME_ID, buf, MINIROVER_CAN_H7_ESTOP_LENGTH - 1U);

        ASSERT_EQ(minirover_can_h7_estop_unpack(&rx, buf, MINIROVER_CAN_H7_ESTOP_LENGTH), 0);
        ASSERT_EQ(rx.stop_reason, tx.stop_reason);
        ASSERT_EQ(rx.hard_lock, tx.hard_lock);
        ASSERT_EQ(rx.seq_cnt, tx.seq_cnt);
        ASSERT_EQ(rx.crc8, rover_crc8_can_compute(
            MINIROVER_CAN_H7_ESTOP_FRAME_ID, buf, MINIROVER_CAN_H7_ESTOP_LENGTH - 1U));
        /* Verifying with G4 ESTOP ID (0x00A) must fail CRC */
        ASSERT_TRUE(rx.crc8 != rover_crc8_can_compute(
            MINIROVER_CAN_G4_ESTOP_FRAME_ID, buf, MINIROVER_CAN_G4_ESTOP_LENGTH - 1U));
    }

    /* 0x209 CAN_H7_ACTUATION_CMD (8 B) */
    {
        struct minirover_can_h7_actuation_cmd_t tx = {0};
        struct minirover_can_h7_actuation_cmd_t rx = {0};
        tx.sys_mode      = MINIROVER_CAN_H7_ACTUATION_CMD_SYS_MODE_SYS_MODE_DEGRADED_CHOICE;
        tx.derating_lvl  = MINIROVER_CAN_H7_ACTUATION_CMD_DERATING_LVL_DERATING_50_PCT_CHOICE;
        tx.maneuver_cmd  = MINIROVER_CAN_H7_ACTUATION_CMD_MANEUVER_CMD_CMD_BRAKE_SMOOTH_CHOICE;
        tx.v_ref         = -250;
        tx.w_ref         = 1200;
        tx.enable_motors = 1U;
        tx.smooth_brake  = 1U;
        tx.seq_cnt       = 255U;

        ASSERT_EQ(minirover_can_h7_actuation_cmd_pack(buf, &tx, sizeof(buf)),
                  (int)MINIROVER_CAN_H7_ACTUATION_CMD_LENGTH);
        buf[7] = rover_crc8_can_compute(MINIROVER_CAN_H7_ACTUATION_CMD_FRAME_ID, buf, 7U);

        ASSERT_EQ(minirover_can_h7_actuation_cmd_unpack(&rx, buf, 8U), 0);
        ASSERT_EQ(rx.sys_mode, tx.sys_mode);
        ASSERT_EQ(rx.derating_lvl, tx.derating_lvl);
        ASSERT_EQ(rx.maneuver_cmd, tx.maneuver_cmd);
        ASSERT_EQ(rx.v_ref, tx.v_ref);
        ASSERT_EQ(rx.w_ref, tx.w_ref);
        ASSERT_EQ(rx.enable_motors, tx.enable_motors);
        ASSERT_EQ(rx.smooth_brake, tx.smooth_brake);
        ASSERT_EQ(rx.seq_cnt, tx.seq_cnt);
        ASSERT_EQ(rx.crc8, buf[7]);
    }

    /* 0x311 CAN_H7_IMU (8 B) */
    {
        struct minirover_can_h7_imu_t tx = {0};
        struct minirover_can_h7_imu_t rx = {0};
        tx.pitch_h7    = -1850;
        tx.roll_h7     = 420;
        tx.yaw_rate_h7 = -750;
        tx.seq_cnt     = 17U;

        ASSERT_EQ(minirover_can_h7_imu_pack(buf, &tx, sizeof(buf)),
                  (int)MINIROVER_CAN_H7_IMU_LENGTH);
        buf[7] = rover_crc8_can_compute(MINIROVER_CAN_H7_IMU_FRAME_ID, buf, 7U);

        ASSERT_EQ(minirover_can_h7_imu_unpack(&rx, buf, 8U), 0);
        ASSERT_EQ(rx.pitch_h7, tx.pitch_h7);
        ASSERT_EQ(rx.roll_h7, tx.roll_h7);
        ASSERT_EQ(rx.yaw_rate_h7, tx.yaw_rate_h7);
        ASSERT_EQ(rx.seq_cnt, tx.seq_cnt);
    }

    /* 0x40B CAN_ESP32_JOYSTICK (7 B, V5.0 BLE 8BitDo) */
    {
        struct minirover_can_esp32_joystick_t tx = {0};
        struct minirover_can_esp32_joystick_t rx = {0};
        tx.joy_x     = -850;
        tx.joy_y     = 1000;
        tx.btn_estop = 0U;
        tx.btn_rearm = 1U;
        tx.joy_valid = 1U;
        tx.seq_cnt   = 99U;

        ASSERT_EQ(minirover_can_esp32_joystick_pack(buf, &tx, sizeof(buf)),
                  (int)MINIROVER_CAN_ESP32_JOYSTICK_LENGTH);
        buf[6] = rover_crc8_can_compute(MINIROVER_CAN_ESP32_JOYSTICK_FRAME_ID, buf, 6U);

        ASSERT_EQ(minirover_can_esp32_joystick_unpack(&rx, buf, 7U), 0);
        ASSERT_EQ(rx.joy_x, tx.joy_x);
        ASSERT_EQ(rx.joy_y, tx.joy_y);
        ASSERT_EQ(rx.btn_rearm, tx.btn_rearm);
        ASSERT_EQ(rx.joy_valid, tx.joy_valid);
        ASSERT_EQ(rx.seq_cnt, tx.seq_cnt);
    }

    /* 0x412 CAN_G4_SONARS (8 B, 12-bit packed ranges) */
    {
        struct minirover_can_g4_sonars_t tx = {0};
        struct minirover_can_g4_sonars_t rx = {0};
        tx.sonar_front_cm    = 145U;
        tx.sonar_left_cm     = 4095U; /* NO_ECHO */
        tx.sonar_right_cm    = 280U;
        tx.sonar_left_valid  = 0U;
        tx.sonar_front_valid = 1U;
        tx.sonar_right_valid = 1U;
        tx.sonar_last_id     = 2U;
        tx.seq_cnt           = 12U;

        ASSERT_EQ(minirover_can_g4_sonars_pack(buf, &tx, sizeof(buf)),
                  (int)MINIROVER_CAN_G4_SONARS_LENGTH);
        buf[7] = rover_crc8_can_compute(MINIROVER_CAN_G4_SONARS_FRAME_ID, buf, 7U);

        ASSERT_EQ(minirover_can_g4_sonars_unpack(&rx, buf, 8U), 0);
        ASSERT_EQ(rx.sonar_front_cm, tx.sonar_front_cm);
        ASSERT_EQ(rx.sonar_left_cm, tx.sonar_left_cm);
        ASSERT_EQ(rx.sonar_right_cm, tx.sonar_right_cm);
        ASSERT_EQ(rx.sonar_front_valid, tx.sonar_front_valid);
        ASSERT_EQ(rx.sonar_last_id, tx.sonar_last_id);
        ASSERT_EQ(rx.seq_cnt, tx.seq_cnt);
    }

    /* 0x419 CAN_H7_PERCEPTION (8 B) & 0x519 CAN_H7_DIAG (6 B) */
    {
        struct minirover_can_h7_perception_t ptx = {0};
        struct minirover_can_h7_perception_t prx = {0};
        ptx.heading       = 27550U;
        ptx.tof_front_cm  = 14U;
        ptx.tof_left_cm   = 80U;
        ptx.tof_right_cm  = 255U;
        ptx.cliff         = 1U;
        ptx.tof_ok        = 1U;
        ptx.mag_ok        = 1U;
        ptx.obs_15cm      = 1U;
        ptx.heading_valid = 1U;
        ptx.seq_cnt       = 5U;

        ASSERT_EQ(minirover_can_h7_perception_pack(buf, &ptx, sizeof(buf)),
                  (int)MINIROVER_CAN_H7_PERCEPTION_LENGTH);
        buf[7] = rover_crc8_can_compute(MINIROVER_CAN_H7_PERCEPTION_FRAME_ID, buf, 7U);
        ASSERT_EQ(minirover_can_h7_perception_unpack(&prx, buf, 8U), 0);
        ASSERT_EQ(prx.heading, ptx.heading);
        ASSERT_EQ(prx.tof_front_cm, ptx.tof_front_cm);
        ASSERT_EQ(prx.cliff, ptx.cliff);
        ASSERT_EQ(prx.obs_15cm, ptx.obs_15cm);

        struct minirover_can_h7_diag_t dtx = {0};
        struct minirover_can_h7_diag_t drx = {0};
        dtx.vbat        = 72U;
        dtx.vbat_low    = 0U;
        dtx.vbat_crit   = 0U;
        dtx.imu_h7_ok   = 1U;
        dtx.sd_ok       = 1U;
        dtx.can_err_cnt = 3U;
        dtx.seq_cnt     = 77U;

        ASSERT_EQ(minirover_can_h7_diag_pack(buf, &dtx, sizeof(buf)),
                  (int)MINIROVER_CAN_H7_DIAG_LENGTH);
        buf[5] = rover_crc8_can_compute(MINIROVER_CAN_H7_DIAG_FRAME_ID, buf, 5U);
        ASSERT_EQ(minirover_can_h7_diag_unpack(&drx, buf, 6U), 0);
        ASSERT_EQ(drx.vbat, dtx.vbat);
        ASSERT_EQ(drx.imu_h7_ok, dtx.imu_h7_ok);
        ASSERT_EQ(drx.can_err_cnt, dtx.can_err_cnt);
    }

    /* 0x513 CAN_ESP32_DIAG (6 B, V5.0 bt_joy_connected bit) */
    {
        struct minirover_can_esp32_diag_t tx = {0};
        struct minirover_can_esp32_diag_t rx = {0};
        tx.uart_link_ok       = 1U;
        tx.g0_alive           = 1U;
        tx.active_master_node = ROVER_NODE_H7;
        tx.bt_joy_connected   = 1U;
        tx.uart_err_cnt       = 2U;
        tx.can_err_cnt        = 1U;
        tx.seq_cnt            = 88U;

        ASSERT_EQ(minirover_can_esp32_diag_pack(buf, &tx, sizeof(buf)),
                  (int)MINIROVER_CAN_ESP32_DIAG_LENGTH);
        buf[5] = rover_crc8_can_compute(MINIROVER_CAN_ESP32_DIAG_FRAME_ID, buf, 5U);
        ASSERT_EQ(minirover_can_esp32_diag_unpack(&rx, buf, 6U), 0);
        ASSERT_EQ(rx.active_master_node, ROVER_NODE_H7);
        ASSERT_EQ(rx.bt_joy_connected, 1U);
        ASSERT_EQ(rx.uart_err_cnt, tx.uart_err_cnt);
    }
}

static void test_uart_bridge_framing(void)
{
    /* Payload deliberately embeds 0xAA 0x55 sync bytes plus valid inner CAN CRC */
    uint8_t can_payload[8] = {0xAAU, 0x55U, 0x10U, 0x20U, 0x30U, 0x40U, 0x07U, 0x00U};
    can_payload[7] = rover_crc8_can_compute(MINIROVER_CAN_G0_ODOM_FRAME_ID, can_payload, 7U);

    uint8_t wire_a[UART_BRIDGE_MAX_FRAME_LEN];
    uint8_t wire_b[UART_BRIDGE_MAX_FRAME_LEN];
    size_t len_a = uart_bridge_encode(
        MINIROVER_CAN_G0_ODOM_FRAME_ID, can_payload, 8U, wire_a, sizeof(wire_a));
    ASSERT_EQ(len_a, UART_BRIDGE_MAX_FRAME_LEN);

    uint8_t estop_payload[4] = {1U, 0U, 9U, 0U};
    estop_payload[3] = rover_crc8_can_compute(MINIROVER_CAN_H7_ESTOP_FRAME_ID, estop_payload, 3U);
    size_t len_b = uart_bridge_encode(
        MINIROVER_CAN_H7_ESTOP_FRAME_ID, estop_payload, 4U, wire_b, sizeof(wire_b));
    ASSERT_EQ(len_b, 10U);

    /* Reject out-of-range parameters */
    ASSERT_EQ(uart_bridge_encode(0x800U, can_payload, 8U, wire_a, sizeof(wire_a)), 0U);
    ASSERT_EQ(uart_bridge_encode(0x209U, can_payload, 9U, wire_a, sizeof(wire_a)), 0U);
    ASSERT_EQ(uart_bridge_encode(0x209U, can_payload, 8U, wire_a, 13U), 0U);

    /* Feed noise + repeated 0xAA + back-to-back frames with zero idle gap */
    uart_bridge_parser_t parser;
    uart_bridge_frame_t frame;
    uart_bridge_parser_init(&parser);

    ASSERT_EQ(uart_bridge_parser_feed(&parser, 0x00U, &frame), UART_BRIDGE_RES_INCOMPLETE);
    ASSERT_EQ(uart_bridge_parser_feed(&parser, 0xAAU, &frame), UART_BRIDGE_RES_INCOMPLETE);

    uart_bridge_result_t res = UART_BRIDGE_RES_INCOMPLETE;
    for (size_t i = 0; i < len_a; i++) {
        res = uart_bridge_parser_feed(&parser, wire_a[i], &frame);
        if (i + 1U < len_a) {
            ASSERT_EQ(res, UART_BRIDGE_RES_INCOMPLETE);
        }
    }
    ASSERT_EQ(res, UART_BRIDGE_RES_FRAME_OK);
    ASSERT_EQ(frame.can_id, MINIROVER_CAN_G0_ODOM_FRAME_ID);
    ASSERT_EQ(frame.len, 8U);
    ASSERT_EQ(memcmp(frame.payload, can_payload, 8U), 0);
    /* Verify inner CAN CRC survived UART transport untouched */
    ASSERT_EQ(frame.payload[7],
              rover_crc8_can_compute(frame.can_id, frame.payload, 7U));

    /* Immediate back-to-back second frame */
    for (size_t i = 0; i < len_b; i++) {
        res = uart_bridge_parser_feed(&parser, wire_b[i], &frame);
        if (i + 1U < len_b) {
            ASSERT_EQ(res, UART_BRIDGE_RES_INCOMPLETE);
        }
    }
    ASSERT_EQ(res, UART_BRIDGE_RES_FRAME_OK);
    ASSERT_EQ(frame.can_id, MINIROVER_CAN_H7_ESTOP_FRAME_ID);
    ASSERT_EQ(frame.len, 4U);
    ASSERT_EQ(memcmp(frame.payload, estop_payload, 4U), 0);

    /* Corrupted CRC8_U must return UART_BRIDGE_RES_ERR_CRC */
    wire_b[len_b - 1U] ^= 0xFFU;
    for (size_t i = 0; i < len_b; i++) {
        res = uart_bridge_parser_feed(&parser, wire_b[i], &frame);
    }
    ASSERT_EQ(res, UART_BRIDGE_RES_ERR_CRC);

    /* Invalid CAN ID (> 0x7FF) must return UART_BRIDGE_RES_ERR_ID */
    ASSERT_EQ(uart_bridge_parser_feed(&parser, UART_BRIDGE_SOF0, &frame), UART_BRIDGE_RES_INCOMPLETE);
    ASSERT_EQ(uart_bridge_parser_feed(&parser, UART_BRIDGE_SOF1, &frame), UART_BRIDGE_RES_INCOMPLETE);
    ASSERT_EQ(uart_bridge_parser_feed(&parser, 0x00U, &frame), UART_BRIDGE_RES_INCOMPLETE);
    ASSERT_EQ(uart_bridge_parser_feed(&parser, 0x08U, &frame), UART_BRIDGE_RES_ERR_ID);
}

int main(void)
{
    test_crc8_vectors();
    test_sequence_freshness();
    test_can_v5_roundtrips();
    test_uart_bridge_framing();

    if (s_tests_failed == 0) {
        printf("PASS: all %d assertions succeeded (ICD v5.0 common protocol).\n", s_tests_run);
        return 0;
    }

    fprintf(stderr, "FAIL: %d of %d assertions failed.\n", s_tests_failed, s_tests_run);
    return 1;
}

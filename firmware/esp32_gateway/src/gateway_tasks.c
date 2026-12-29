/**
 * @file    gateway_tasks.c
 * @brief   ESP32-S3 CAN-UART Gateway FreeRTOS tasks (ICD v3.0 sections 5 & 8.4).
 *
 *          Tasks implemented:
 *          - T_ESP_CAN2UART (prio 5): Unfiltered ESTOP forwarding, symmetric
 *            60 ms master failover (H7 <-> G4), 120 ms total-loss ESTOP (0x00B),
 *            and TWAI bus-off auto-recovery.
 *          - T_ESP_UART2CAN (prio 5): Byte-oriented FSM decoding of G0 telemetry
 *            (0x30C, 0x314, 0x31C) and transparent TWAI publication without
 *            recomputing the inner end-to-end CAN CRC-8.
 *          - T_ESP_Diag     (prio 2): Periodic 200 ms transmission of 0x513
 *            CAN_ESP32_DIAG and 1 Hz UART0 status summary.
 *
 * @author  Team ConFiG
 * @date    2026-12-14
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

#include "gateway_tasks.h"
#include "gateway_config.h"
#include "ble_joystick.h"
#include "uart_bridge.h"

#include "minirover.h"
#include "rover_crc8.h"

#include <stdio.h>
#include <string.h>

#include "esp_err.h"
#include "esp_idf_version.h"
#include "driver/twai.h"
#include "driver/uart.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

/* ========================================================================== */
/* Internal Types & Shared State                                              */
/* ========================================================================== */

/**
 * @brief Per-stream cyclic sequence counter tracker with outage re-sync.
 */
typedef struct {
    bool     initialized;
    uint8_t  prev_seq;
    uint32_t last_rx_ms;
} seq_tracker_t;

/**
 * @brief Shared gateway state protected by g_state_mutex.
 */
typedef struct {
    uint8_t  active_master_node; /**< NODE_NONE(0), NODE_H7(1), or NODE_G4(2) */
    uint8_t  uart_link_ok;       /**< 1 once valid UART frames are flowing from G0 */
    uint8_t  g0_alive;           /**< 1 if valid G0 telemetry received within 60 ms */
    uint8_t  bt_joy_connected;   /**< 1 if 8BitDo BLE HID controller is connected */
    uint8_t  uart_err_cnt;       /**< Saturating UART parser/CRC8_U error counter */
    uint8_t  can_err_cnt;        /**< Saturating CAN CRC/bus error counter */
    uint32_t last_master_cmd_ms; /**< Timestamp of last valid active master actuation cmd */
    uint32_t last_g0_rx_ms;      /**< Timestamp of last valid G0 telemetry packet */
    uint32_t can_rx_total;       /**< Total valid CAN frames seen (bench telemetry) */
    uint32_t uart_rx_total;      /**< Total valid UART frames seen (bench telemetry) */
} gw_state_t;

static SemaphoreHandle_t g_state_mutex = NULL;
static gw_state_t        g_state;

static seq_tracker_t g_seq_h7_act  = {0};
static seq_tracker_t g_seq_g4_act  = {0};
static seq_tracker_t g_seq_g4_diag = {0};
static seq_tracker_t g_seq_h7_diag = {0};
#if GW_DEBUG_VERBOSE
static seq_tracker_t g_seq_g4_sonars = {0};
#endif

/* ========================================================================== */
/* Local Helper Functions                                                     */
/* ========================================================================== */

static uint32_t gw_now_ms(void)
{
    return (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);
}

static void gw_inc_can_err(void)
{
    if (xSemaphoreTake(g_state_mutex, pdMS_TO_TICKS(5)) == pdTRUE) {
        if (g_state.can_err_cnt < 255U) {
            g_state.can_err_cnt++;
        }
        xSemaphoreGive(g_state_mutex);
    }
}

static void gw_inc_uart_err(void)
{
    if (xSemaphoreTake(g_state_mutex, pdMS_TO_TICKS(5)) == pdTRUE) {
        if (g_state.uart_err_cnt < 255U) {
            g_state.uart_err_cnt++;
        }
        xSemaphoreGive(g_state_mutex);
    }
}

/**
 * @brief  Check sequence counter freshness with clean re-sync after >120 ms outage.
 */
static bool gw_seq_check_and_update(seq_tracker_t *trk, uint8_t new_seq, uint32_t now_ms)
{
    if (!trk->initialized || ((now_ms - trk->last_rx_ms) > GW_TOTAL_LOSS_MS)) {
        trk->initialized = true;
        trk->prev_seq    = new_seq;
        trk->last_rx_ms  = now_ms;
        return true;
    }

    if (rover_seq_is_fresh(new_seq, trk->prev_seq)) {
        trk->prev_seq   = new_seq;
        trk->last_rx_ms = now_ms;
        return true;
    }

    return false;
}

/**
 * @brief  Verify end-to-end CAN CRC-8 (ICD v3.0 section 4.2).
 */
static bool gw_verify_can_crc(uint16_t can_id, const uint8_t *data, uint8_t dlc)
{
    if ((data == NULL) || (dlc < 2U) || (dlc > 8U)) {
        return false;
    }
    const uint8_t expected = rover_crc8_can_compute(can_id, data, (uint8_t)(dlc - 1U));
    return (expected == data[dlc - 1U]);
}

/**
 * @brief  Encapsulate a CAN frame and transmit it over UART2 to STM32G071.
 */
static void gw_send_uart_frame(uint16_t can_id, const uint8_t *payload, uint8_t len)
{
    uint8_t wire_buf[UART_BRIDGE_MAX_FRAME_LEN];
    const size_t wire_len = uart_bridge_encode(can_id, payload, len, wire_buf, sizeof(wire_buf));
    if (wire_len > 0U) {
        (void)uart_write_bytes(GW_UART2_PORT, (const char *)wire_buf, wire_len);
    }
}

/**
 * @brief  Build and transmit a synthetic UART-only ESTOP (0x00B, STOP_COMM_LOST)
 *         to STM32G071 per ICD v3.0 section 5 rule 3.
 */
static void gw_send_comm_loss_estop_to_g0(uint8_t seq)
{
    uint8_t payload[MINIROVER_CAN_H7_ESTOP_LENGTH];
    payload[0] = MINIROVER_CAN_H7_ESTOP_STOP_REASON_STOP_COMM_LOST_CHOICE;
    payload[1] = 0U; /* hard_lock = 0 (rearmable once supervisors recover) */
    payload[2] = seq;
    payload[3] = rover_crc8_can_compute(GW_ESP32_UART_ESTOP_ID, payload, 3U);

    gw_send_uart_frame(GW_ESP32_UART_ESTOP_ID, payload, sizeof(payload));
}

/**
 * @brief  Map node ID to short printable label for console diagnostics.
 */
static const char *gw_node_name(uint8_t node_id)
{
    switch (node_id) {
        case MINIROVER_CAN_ESP32_DIAG_ACTIVE_MASTER_NODE_NODE_H7_CHOICE:
            return "H7";
        case MINIROVER_CAN_ESP32_DIAG_ACTIVE_MASTER_NODE_NODE_G4_CHOICE:
            return "G4";
        default:
            return "NONE";
    }
}

/**
 * @brief  Service TWAI controller alerts (bus-off auto-recovery & error counts).
 */
static void gw_service_twai_alerts(void)
{
    uint32_t alerts = 0U;
    if (twai_read_alerts(&alerts, 0) != ESP_OK) {
        return;
    }

    if ((alerts & TWAI_ALERT_BUS_OFF) != 0U) {
        gw_inc_can_err();
        printf("[TWAI] BUS-OFF detected -> initiating recovery\r\n");
        (void)twai_initiate_recovery();
    }
    if ((alerts & TWAI_ALERT_BUS_RECOVERED) != 0U) {
        printf("[TWAI] Bus recovered -> restarting driver\r\n");
        (void)twai_start();
    }
    if ((alerts & (TWAI_ALERT_BUS_ERROR | TWAI_ALERT_RX_QUEUE_FULL | TWAI_ALERT_ARB_LOST)) != 0U) {
        gw_inc_can_err();
    }
}

/**
 * @brief  Handle an incoming validated ACTUATION_CMD (0x209 from H7 or 0x20A from G4)
 *         applying the symmetric 60 ms failover rule (ICD v3.0 section 5 rule 2).
 */
static void gw_handle_actuation_cmd(uint16_t       can_id,
                                    uint8_t        src_node,
                                    const uint8_t *data,
                                    uint8_t        dlc,
                                    seq_tracker_t *seq_trk,
                                    uint32_t       now_ms)
{
    if ((dlc != MINIROVER_CAN_H7_ACTUATION_CMD_LENGTH) ||
        !gw_verify_can_crc(can_id, data, dlc)) {
        gw_inc_can_err();
        return;
    }

    /* seq_cnt is byte 6 on both 0x209 and 0x20A */
    if (!gw_seq_check_and_update(seq_trk, data[6], now_ms)) {
        return;
    }

    bool forward_to_g0 = false;
    bool master_changed = false;
    uint8_t old_master = 0U;

    if (xSemaphoreTake(g_state_mutex, pdMS_TO_TICKS(5)) == pdTRUE) {
        g_state.can_rx_total++;
        const uint32_t silent_ms = now_ms - g_state.last_master_cmd_ms;

        if (g_state.active_master_node == src_node) {
            g_state.last_master_cmd_ms = now_ms;
            forward_to_g0 = true;
        } else if ((g_state.active_master_node ==
                    MINIROVER_CAN_ESP32_DIAG_ACTIVE_MASTER_NODE_NODE_NONE_CHOICE) ||
                   (silent_ms > GW_MASTER_FAILOVER_MS)) {
            old_master                 = g_state.active_master_node;
            g_state.active_master_node = src_node;
            g_state.last_master_cmd_ms = now_ms;
            forward_to_g0              = true;
            master_changed             = true;
        }
        xSemaphoreGive(g_state_mutex);
    }

    if (master_changed) {
        printf("[GW] Active master switched: %s -> %s\r\n",
               gw_node_name(old_master), gw_node_name(src_node));
    }

    if (forward_to_g0) {
        /* Forward exact CAN payload untouched (end-to-end CRC protection) */
        gw_send_uart_frame(can_id, data, dlc);

#if GW_DEBUG_VERBOSE
        static uint32_t act_log_div = 0U;
        act_log_div++;
        if (act_log_div >= 25U) {
            act_log_div = 0U;
            struct minirover_can_g4_actuation_cmd_t cmd;
            if (minirover_can_g4_actuation_cmd_unpack(&cmd, data, dlc) == 0) {
                printf("[CAN->UART] ID=0x%03X | seq=%3u | mode=%u | v=%4d mm/s | w=%4d | en=%u | brk=%u\r\n",
                       can_id,
                       (unsigned)cmd.seq_cnt,
                       (unsigned)cmd.sys_mode,
                       (int)cmd.v_ref,
                       (int)cmd.w_ref,
                       (unsigned)cmd.enable_motors,
                       (unsigned)cmd.smooth_brake);
            }
        }
#endif
    }
}

/* ========================================================================== */
/* FreeRTOS Tasks (ICD v3.0 section 8.4)                                      */
/* ========================================================================== */

/**
 * @brief  T_ESP_CAN2UART: Receive CAN frames from TWAI, enforce ESTOP/failover
 *         rules, and forward commands over UART2 to STM32G071.
 */
static void task_can2uart(void *arg)
{
    (void)arg;

    twai_message_t rx_msg;
    uint8_t        comm_loss_seq       = 0U;
    uint32_t       last_comm_loss_tx_ms = 0U;
    uint32_t       diag_log_div        = 0U;
#if GW_DEBUG_VERBOSE
    uint32_t       sonar_log_div       = 0U;
#endif

    for (;;) {
        gw_service_twai_alerts();

        const esp_err_t err = twai_receive(&rx_msg, pdMS_TO_TICKS(GW_CAN_RX_POLL_TIMEOUT_MS));
        const uint32_t  now_ms = gw_now_ms();

        if (err == ESP_OK) {
            /* Ignore extended or RTR frames (ICD v3.0 uses Classic CAN 2.0A data frames) */
            if (!rx_msg.extd && !rx_msg.rtr && (rx_msg.data_length_code <= 8U)) {
                const uint16_t id  = (uint16_t)rx_msg.identifier;
                const uint8_t  dlc = rx_msg.data_length_code;

                switch (id) {
                    /* Rule 1: ESTOP forwarded immediately regardless of active master */
                    case MINIROVER_CAN_H7_ESTOP_FRAME_ID:
                    case MINIROVER_CAN_G4_ESTOP_FRAME_ID:
                        if ((dlc == MINIROVER_CAN_H7_ESTOP_LENGTH) &&
                            gw_verify_can_crc(id, rx_msg.data, dlc)) {
                            if (xSemaphoreTake(g_state_mutex, pdMS_TO_TICKS(5)) == pdTRUE) {
                                g_state.can_rx_total++;
                                xSemaphoreGive(g_state_mutex);
                            }
                            gw_send_uart_frame(id, rx_msg.data, dlc);
#if GW_DEBUG_VERBOSE
                            printf("[CAN_RX] ESTOP ID=0x%03X | reason=%u | lock=%u | seq=%u -> UART2\r\n",
                                   id, rx_msg.data[0], (rx_msg.data[1] & 0x01U), rx_msg.data[2]);
#endif
                        } else {
                            gw_inc_can_err();
                        }
                        break;

                    /* Rule 2: Symmetric master selection (H7 primary, G4 backup) */
                    case MINIROVER_CAN_H7_ACTUATION_CMD_FRAME_ID:
                        gw_handle_actuation_cmd(
                            id,
                            MINIROVER_CAN_ESP32_DIAG_ACTIVE_MASTER_NODE_NODE_H7_CHOICE,
                            rx_msg.data,
                            dlc,
                            &g_seq_h7_act,
                            now_ms);
                        break;

                    case MINIROVER_CAN_G4_ACTUATION_CMD_FRAME_ID:
                        gw_handle_actuation_cmd(
                            id,
                            MINIROVER_CAN_ESP32_DIAG_ACTIVE_MASTER_NODE_NODE_G4_CHOICE,
                            rx_msg.data,
                            dlc,
                            &g_seq_g4_act,
                            now_ms);
                        break;

                    /* Bench observability: validate & decode G4_DIAG (0x50A) */
                    case MINIROVER_CAN_G4_DIAG_FRAME_ID:
                        if ((dlc == MINIROVER_CAN_G4_DIAG_LENGTH) &&
                            gw_verify_can_crc(id, rx_msg.data, dlc)) {
                            struct minirover_can_g4_diag_t g4_diag;
                            if (minirover_can_g4_diag_unpack(&g4_diag, rx_msg.data, dlc) == 0) {
                                const bool fresh = gw_seq_check_and_update(
                                    &g_seq_g4_diag, g4_diag.seq_cnt, now_ms);
                                if (xSemaphoreTake(g_state_mutex, pdMS_TO_TICKS(5)) == pdTRUE) {
                                    g_state.can_rx_total++;
                                    xSemaphoreGive(g_state_mutex);
                                }
#if GW_DEBUG_VERBOSE
                                diag_log_div++;
                                if ((diag_log_div >= 5U) || !fresh) {
                                    diag_log_div = 0U;
                                    printf("[CAN_RX] ID=0x50A (G4_DIAG) | seq=%3u (%s) | T=%d.%02d C | state=%u | CRC=OK\r\n",
                                           g4_diag.seq_cnt,
                                           fresh ? "OK" : "STALE",
                                           (int)(g4_diag.temp_g4 / 100),
                                           (int)((g4_diag.temp_g4 < 0 ? -g4_diag.temp_g4 : g4_diag.temp_g4) % 100),
                                           g4_diag.thermal_state);
                                }
#endif
                            }
                        } else {
                            gw_inc_can_err();
#if GW_DEBUG_VERBOSE
                            printf("[CAN_RX] ID=0x50A | CRC=ERR (discarded)\r\n");
#endif
                        }
                        break;

                    /* Bench observability: validate & decode H7_DIAG (0x519) */
                    case MINIROVER_CAN_H7_DIAG_FRAME_ID:
                        if ((dlc == MINIROVER_CAN_H7_DIAG_LENGTH) &&
                            gw_verify_can_crc(id, rx_msg.data, dlc)) {
                            struct minirover_can_h7_diag_t h7_diag;
                            if (minirover_can_h7_diag_unpack(&h7_diag, rx_msg.data, dlc) == 0) {
                                (void)gw_seq_check_and_update(&g_seq_h7_diag, h7_diag.seq_cnt, now_ms);
                                if (xSemaphoreTake(g_state_mutex, pdMS_TO_TICKS(5)) == pdTRUE) {
                                    g_state.can_rx_total++;
                                    xSemaphoreGive(g_state_mutex);
                                }
                            }
                        } else {
                            gw_inc_can_err();
                        }
                        break;

#if GW_DEBUG_VERBOSE
                    /* Bench observability only: decode G4_SONARS (0x412, not bridged to G0) */
                    case MINIROVER_CAN_G4_SONARS_FRAME_ID:
                        if ((dlc == MINIROVER_CAN_G4_SONARS_LENGTH) &&
                            gw_verify_can_crc(id, rx_msg.data, dlc)) {
                            struct minirover_can_g4_sonars_t g4_son;
                            if (minirover_can_g4_sonars_unpack(&g4_son, rx_msg.data, dlc) == 0) {
                                const bool fresh = gw_seq_check_and_update(
                                    &g_seq_g4_sonars, g4_son.seq_cnt, now_ms);
                                if (xSemaphoreTake(g_state_mutex, pdMS_TO_TICKS(5)) == pdTRUE) {
                                    g_state.can_rx_total++;
                                    xSemaphoreGive(g_state_mutex);
                                }
                                sonar_log_div++;
                                if ((sonar_log_div >= 17U) || !fresh) {
                                    sonar_log_div = 0U;
                                    static const char k_sid[3] = { 'L', 'F', 'R' };
                                    const char last_ch = (g4_son.sonar_last_id < 3U) ? k_sid[g4_son.sonar_last_id] : '?';
                                    printf("[CAN_RX] ID=0x412 (G4_SONARS) | seq=%3u (%s) | L=%4u F=%4u R=%4u cm | v=%u%u%u | last=%c | CRC=OK\r\n",
                                           g4_son.seq_cnt,
                                           fresh ? "OK" : "STALE",
                                           (unsigned)g4_son.sonar_left_cm,
                                           (unsigned)g4_son.sonar_front_cm,
                                           (unsigned)g4_son.sonar_right_cm,
                                           (unsigned)g4_son.sonar_left_valid,
                                           (unsigned)g4_son.sonar_front_valid,
                                           (unsigned)g4_son.sonar_right_valid,
                                           last_ch);
                                }
                            }
                        } else {
                            gw_inc_can_err();
                            printf("[CAN_RX] ID=0x412 | CRC=ERR (discarded)\r\n");
                        }
                        break;
#endif

                    default:
                        /* Other CAN frames (consensus, sensors, IMU) are not bridged to G0 */
                        break;
                }
            }
        }

        /* Rule 3: Total master loss (> 120 ms without valid 0x209/0x20A) */
        bool send_comm_loss = false;
        bool transitioned_to_none = false;

        if (xSemaphoreTake(g_state_mutex, pdMS_TO_TICKS(5)) == pdTRUE) {
            if (g_state.active_master_node !=
                MINIROVER_CAN_ESP32_DIAG_ACTIVE_MASTER_NODE_NODE_NONE_CHOICE) {
                if ((now_ms - g_state.last_master_cmd_ms) > GW_TOTAL_LOSS_MS) {
                    g_state.active_master_node =
                        MINIROVER_CAN_ESP32_DIAG_ACTIVE_MASTER_NODE_NODE_NONE_CHOICE;
                    transitioned_to_none = true;
                    send_comm_loss       = true;
                }
            } else if ((now_ms - last_comm_loss_tx_ms) >= GW_ESTOP_REPEAT_MS) {
                send_comm_loss = true;
            }
            xSemaphoreGive(g_state_mutex);
        }

        if (transitioned_to_none) {
            printf("[GW] No actuation cmd > %u ms -> active_master=NONE (sending 0x00B ESTOP to G0)\r\n",
                   (unsigned)GW_TOTAL_LOSS_MS);
        }
        if (send_comm_loss) {
            gw_send_comm_loss_estop_to_g0(comm_loss_seq++);
            last_comm_loss_tx_ms = now_ms;
        }
    }
}

/**
 * @brief  T_ESP_UART2CAN: Receive framed packets from STM32G071 over UART2,
 *         validate CRC8_U via FSM, and publish G0 telemetry transparently on TWAI.
 */
static void task_uart2can(void *arg)
{
    (void)arg;

    uart_bridge_parser_t parser;
    uart_bridge_parser_init(&parser);

    uint8_t rx_chunk[64];
    uart_bridge_frame_t frame;
    uint32_t loopback_log_div = 0U;

    for (;;) {
        const int rx_len = uart_read_bytes(
            GW_UART2_PORT,
            rx_chunk,
            sizeof(rx_chunk),
            pdMS_TO_TICKS(GW_UART_RX_POLL_TIMEOUT_MS));

        const uint32_t now_ms = gw_now_ms();

        if (rx_len > 0) {
            for (int i = 0; i < rx_len; i++) {
                const uart_bridge_result_t res =
                    uart_bridge_parser_feed(&parser, rx_chunk[i], &frame);

                if (res == UART_BRIDGE_RES_FRAME_OK) {
                    const bool is_g0_telemetry =
                        ((frame.can_id == MINIROVER_CAN_G0_ODOM_FRAME_ID) &&
                         (frame.len == MINIROVER_CAN_G0_ODOM_LENGTH)) ||
                        ((frame.can_id == MINIROVER_CAN_G0_IMU_FRAME_ID) &&
                         (frame.len == MINIROVER_CAN_G0_IMU_LENGTH)) ||
                        ((frame.can_id == MINIROVER_CAN_G0_POSE_FRAME_ID) &&
                         (frame.len == MINIROVER_CAN_G0_POSE_LENGTH));

                    if (is_g0_telemetry) {
                        /* Publish verbatim on CAN (never recompute G0's end-to-end CRC-8) */
                        twai_message_t tx_msg;
                        memset(&tx_msg, 0, sizeof(tx_msg));
                        tx_msg.identifier       = frame.can_id;
                        tx_msg.data_length_code = frame.len;
                        memcpy(tx_msg.data, frame.payload, frame.len);

                        if (twai_transmit(&tx_msg, pdMS_TO_TICKS(5)) != ESP_OK) {
                            gw_inc_can_err();
                        }

                        if (xSemaphoreTake(g_state_mutex, pdMS_TO_TICKS(5)) == pdTRUE) {
                            g_state.uart_link_ok  = 1U;
                            g_state.g0_alive      = 1U;
                            g_state.last_g0_rx_ms = now_ms;
                            g_state.uart_rx_total++;
                            xSemaphoreGive(g_state_mutex);
                        }

#if GW_DEBUG_VERBOSE
                        if (frame.can_id == MINIROVER_CAN_G0_ODOM_FRAME_ID) {
                            static uint32_t odom_log_div = 0U;
                            odom_log_div++;
                            if (odom_log_div >= 25U) {
                                odom_log_div = 0U;
                                const bool can_crc_ok =
                                    gw_verify_can_crc(frame.can_id, frame.payload, frame.len);
                                struct minirover_can_g0_odom_t odom;
                                if (minirover_can_g0_odom_unpack(&odom, frame.payload, frame.len) == 0) {
                                    printf("[UART->CAN] ID=0x30C (G0_ODOM) | seq=%3u | vL=%4d vR=%4d mm/s | pwm=%3u%% | en=%u | CAN_CRC=%s\r\n",
                                           (unsigned)odom.seq_cnt,
                                           (int)odom.v_l_meas,
                                           (int)odom.v_r_meas,
                                           (unsigned)odom.pwm_avg_pct,
                                           (unsigned)odom.motors_enabled,
                                           can_crc_ok ? "OK" : "ERR");
                                }
                            }
                        }
#endif
                    } else {
                        /* Useful during bench UART2 loopback tests (GPIO17 <-> GPIO16) */
                        if (xSemaphoreTake(g_state_mutex, pdMS_TO_TICKS(5)) == pdTRUE) {
                            g_state.uart_link_ok = 1U;
                            g_state.uart_rx_total++;
                            xSemaphoreGive(g_state_mutex);
                        }
#if GW_DEBUG_VERBOSE
                        loopback_log_div++;
                        if (loopback_log_div >= 25U) {
                            loopback_log_div = 0U;
                            printf("[UART_RX] Valid CRC8_U frame ID=0x%03X len=%u (loopback/non-G0, not bridged)\r\n",
                                   frame.can_id, frame.len);
                        }
#endif
                    }
                } else if (res != UART_BRIDGE_RES_INCOMPLETE) {
                    gw_inc_uart_err();
                }
            }
        }

        /* Expire g0_alive if no valid G0 telemetry arrived within 60 ms */
        if (xSemaphoreTake(g_state_mutex, pdMS_TO_TICKS(5)) == pdTRUE) {
            if ((g_state.g0_alive != 0U) &&
                ((now_ms - g_state.last_g0_rx_ms) > GW_G0_ALIVE_TIMEOUT_MS)) {
                g_state.g0_alive = 0U;
                printf("[GW] G0 telemetry timeout (> %u ms) -> g0_alive=0\r\n",
                       (unsigned)GW_G0_ALIVE_TIMEOUT_MS);
            }
            xSemaphoreGive(g_state_mutex);
        }
    }
}

/**
 * @brief  T_ESP_Diag: Periodically transmit 0x513 CAN_ESP32_DIAG every 200 ms
 *         using cantools + ICD v3.0 end-to-end CRC-8.
 */
static void task_diag(void *arg)
{
    (void)arg;

    TickType_t last_wake = xTaskGetTickCount();
    uint8_t    seq_cnt   = 0U;
    uint32_t   log_div   = 0U;

    for (;;) {
        gw_state_t snap = {0};
        if (xSemaphoreTake(g_state_mutex, pdMS_TO_TICKS(5)) == pdTRUE) {
            snap = g_state;
            xSemaphoreGive(g_state_mutex);
        }

        struct minirover_can_esp32_diag_t diag = {0};
        diag.uart_link_ok       = snap.uart_link_ok;
        diag.g0_alive           = snap.g0_alive;
        diag.active_master_node = snap.active_master_node;
        diag.bt_joy_connected   = ble_joystick_is_connected() ? 1U : 0U;
        diag.uart_err_cnt       = snap.uart_err_cnt;
        diag.can_err_cnt        = snap.can_err_cnt;
        diag.seq_cnt            = seq_cnt++;
        diag.crc8               = 0U;

        uint8_t tx_buf[MINIROVER_CAN_ESP32_DIAG_LENGTH];
        if (minirover_can_esp32_diag_pack(tx_buf, &diag, sizeof(tx_buf)) ==
            (int)MINIROVER_CAN_ESP32_DIAG_LENGTH) {
            tx_buf[MINIROVER_CAN_ESP32_DIAG_LENGTH - 1U] = rover_crc8_can_compute(
                (uint16_t)MINIROVER_CAN_ESP32_DIAG_FRAME_ID,
                tx_buf,
                MINIROVER_CAN_ESP32_DIAG_LENGTH - 1U);

            twai_message_t tx_msg;
            memset(&tx_msg, 0, sizeof(tx_msg));
            tx_msg.identifier       = MINIROVER_CAN_ESP32_DIAG_FRAME_ID;
            tx_msg.data_length_code = MINIROVER_CAN_ESP32_DIAG_LENGTH;
            memcpy(tx_msg.data, tx_buf, MINIROVER_CAN_ESP32_DIAG_LENGTH);

            if (twai_transmit(&tx_msg, pdMS_TO_TICKS(10)) != ESP_OK) {
                gw_inc_can_err();
            }
        }

        log_div++;
        if (log_div >= GW_DIAG_LOG_DIVIDER) {
            log_div = 0U;
            ble_joystick_state_t j_st;
            ble_joystick_get_state(&j_st);
            printf("[ESP_DIAG] TX 0x513 seq=%3u | master=%s | g0=%u | uart=%u | bt=%u (hid=%lu) | can_rx=%lu | uart_rx=%lu | err(C/U)=%u/%u\r\n",
                   diag.seq_cnt,
                   gw_node_name(snap.active_master_node),
                   snap.g0_alive,
                   snap.uart_link_ok,
                   diag.bt_joy_connected,
                   (unsigned long)j_st.report_count,
                   (unsigned long)snap.can_rx_total,
                   (unsigned long)snap.uart_rx_total,
                   snap.can_err_cnt,
                   snap.uart_err_cnt);
        }

        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(GW_DIAG_PERIOD_MS));
    }
}

/**
 * @brief  T_ESP_BT_Joy: Transmit 0x40B CAN_ESP32_JOYSTICK every 20 ms on Core 0,
 *         plus immediate (< 1 ms) transmission upon BTN1 (E-Stop) rising edge
 *         (ICD v5.0 section 5 rule 5 & section 8.4).
 */
static void task_bt_joy(void *arg)
{
    (void)arg;

    ble_joystick_set_estop_notify_task(xTaskGetCurrentTaskHandle());

    const TickType_t period_ticks = pdMS_TO_TICKS(GW_BT_JOY_PERIOD_MS);
    TickType_t       next_wake    = xTaskGetTickCount() + period_ticks;
    uint8_t          seq_cnt      = 0U;

#if GW_DEBUG_VERBOSE
    ble_joystick_state_t prev_log      = {0};
    bool                 prev_log_init = false;
    uint32_t             last_log_ms   = 0U;
#endif

    for (;;) {
        const TickType_t now_tick   = xTaskGetTickCount();
        const int32_t    diff_ticks = (int32_t)(next_wake - now_tick);
        const TickType_t wait_ticks = (diff_ticks > 0) ? (TickType_t)diff_ticks : 0U;

        const uint32_t notified     = ulTaskNotifyTake(pdTRUE, wait_ticks);
        const bool     estop_urgent = (notified > 0U);

        ble_joystick_state_t joy;
        ble_joystick_get_state(&joy);

        struct minirover_can_esp32_joystick_t msg = {0};
        msg.joy_x          = joy.joy_x;
        msg.joy_y          = joy.joy_y;
        msg.btn_estop      = joy.btn_estop;
        msg.btn_rearm      = joy.btn_rearm;
        msg.rev_unlock_rsv = 0U;
        msg.joy_valid      = joy.joy_valid;
        msg.seq_cnt        = seq_cnt++;
        msg.crc8           = 0U;

        uint8_t tx_buf[MINIROVER_CAN_ESP32_JOYSTICK_LENGTH];
        if (minirover_can_esp32_joystick_pack(tx_buf, &msg, sizeof(tx_buf)) ==
            (int)MINIROVER_CAN_ESP32_JOYSTICK_LENGTH) {
            tx_buf[MINIROVER_CAN_ESP32_JOYSTICK_LENGTH - 1U] = rover_crc8_can_compute(
                (uint16_t)MINIROVER_CAN_ESP32_JOYSTICK_FRAME_ID,
                tx_buf,
                MINIROVER_CAN_ESP32_JOYSTICK_LENGTH - 1U);

            twai_message_t tx_msg;
            memset(&tx_msg, 0, sizeof(tx_msg));
            tx_msg.identifier       = MINIROVER_CAN_ESP32_JOYSTICK_FRAME_ID;
            tx_msg.data_length_code = MINIROVER_CAN_ESP32_JOYSTICK_LENGTH;
            memcpy(tx_msg.data, tx_buf, MINIROVER_CAN_ESP32_JOYSTICK_LENGTH);

            if (twai_transmit(&tx_msg, pdMS_TO_TICKS(5)) != ESP_OK) {
                gw_inc_can_err();
            }
        }

#if GW_DEBUG_VERBOSE
        const uint32_t now_ms = gw_now_ms();
        const bool discrete_changed =
            !prev_log_init ||
            (joy.joy_valid != prev_log.joy_valid) ||
            (joy.btn_estop != prev_log.btn_estop) ||
            (joy.btn_rearm != prev_log.btn_rearm);
        const bool axis_changed =
            (joy.joy_x != prev_log.joy_x) ||
            (joy.joy_y != prev_log.joy_y);

        if (estop_urgent || discrete_changed ||
            (axis_changed && ((now_ms - last_log_ms) >= GW_BT_JOY_LOG_MIN_MS))) {
            prev_log      = joy;
            prev_log_init = true;
            last_log_ms   = now_ms;
            printf("[BT_JOY] TX 0x40B seq=%3u | X=%5d Y=%5d | ESTOP=%u REARM=%u | valid=%u | batt=%u%%%s\r\n",
                   (unsigned)msg.seq_cnt,
                   (int)msg.joy_x,
                   (int)msg.joy_y,
                   (unsigned)msg.btn_estop,
                   (unsigned)msg.btn_rearm,
                   (unsigned)msg.joy_valid,
                   (unsigned)joy.battery_pct,
                   estop_urgent ? " [URGENT]" : "");
        }
#endif

        if (!estop_urgent) {
            next_wake += period_ticks;
            if ((int32_t)(next_wake - xTaskGetTickCount()) <= 0) {
                next_wake = xTaskGetTickCount() + period_ticks;
            }
        }
    }
}

/* ========================================================================== */
/* Hardware Initialization & Entry Point                                      */
/* ========================================================================== */

static bool gw_init_twai(void)
{
    twai_general_config_t g_config =
        TWAI_GENERAL_CONFIG_DEFAULT(GW_TWAI_TX_PIN, GW_TWAI_RX_PIN, TWAI_MODE_NORMAL);
    g_config.tx_queue_len = GW_TWAI_TX_QUEUE_LEN;
    g_config.rx_queue_len = GW_TWAI_RX_QUEUE_LEN;
    g_config.alerts_enabled =
        TWAI_ALERT_BUS_OFF |
        TWAI_ALERT_BUS_RECOVERED |
        TWAI_ALERT_BUS_ERROR |
        TWAI_ALERT_RX_QUEUE_FULL |
        TWAI_ALERT_ARB_LOST;

    /* Exact 250 kbps, 16 TQ/bit, Sample Point 75.0%, SJW = 1 (ICD v3.0 section 1.4) */
#if ESP_IDF_VERSION_MAJOR >= 5
    twai_timing_config_t t_config = {
        .clk_src              = TWAI_CLK_SRC_DEFAULT,
        .quanta_resolution_hz = GW_TWAI_QUANTA_HZ,
        .brp                  = 0U,
        .tseg_1               = GW_TWAI_TSEG1,
        .tseg_2               = GW_TWAI_TSEG2,
        .sjw                  = GW_TWAI_SJW,
        .triple_sampling      = false
    };
#else
    twai_timing_config_t t_config = {
        .brp                  = GW_TWAI_BRP_80MHZ,
        .tseg_1               = GW_TWAI_TSEG1,
        .tseg_2               = GW_TWAI_TSEG2,
        .sjw                  = GW_TWAI_SJW,
        .triple_sampling      = false
    };
#endif

    twai_filter_config_t f_config = TWAI_FILTER_CONFIG_ACCEPT_ALL();

    esp_err_t err = twai_driver_install(&g_config, &t_config, &f_config);
    if (err != ESP_OK) {
        printf("[ERR] twai_driver_install failed: %d\r\n", (int)err);
        return false;
    }

    err = twai_start();
    if (err != ESP_OK) {
        printf("[ERR] twai_start failed: %d\r\n", (int)err);
        return false;
    }

    printf("[INIT] TWAI started: 250 kbps, SP=75%%, TX=GPIO%d, RX=GPIO%d\r\n",
           (int)GW_TWAI_TX_PIN, (int)GW_TWAI_RX_PIN);
    return true;
}

static bool gw_init_uart2(void)
{
    const uart_config_t u_cfg = {
        .baud_rate           = GW_UART2_BAUDRATE,
        .data_bits           = UART_DATA_8_BITS,
        .parity              = UART_PARITY_DISABLE,
        .stop_bits           = UART_STOP_BITS_1,
        .flow_ctrl           = UART_HW_FLOWCTRL_DISABLE,
        .rx_flow_ctrl_thresh = 0U,
#if ESP_IDF_VERSION_MAJOR >= 5
        .source_clk          = UART_SCLK_DEFAULT
#else
        .source_clk          = UART_SCLK_APB
#endif
    };

    esp_err_t err = uart_driver_install(
        GW_UART2_PORT, GW_UART2_RX_BUF_SIZE, GW_UART2_TX_BUF_SIZE, 0, NULL, 0);
    if (err != ESP_OK) {
        printf("[ERR] uart_driver_install(UART2) failed: %d\r\n", (int)err);
        return false;
    }

    err = uart_param_config(GW_UART2_PORT, &u_cfg);
    if (err != ESP_OK) {
        printf("[ERR] uart_param_config(UART2) failed: %d\r\n", (int)err);
        return false;
    }

    err = uart_set_pin(
        GW_UART2_PORT,
        GW_UART2_TX_PIN,
        GW_UART2_RX_PIN,
        UART_PIN_NO_CHANGE,
        UART_PIN_NO_CHANGE);
    if (err != ESP_OK) {
        printf("[ERR] uart_set_pin(UART2) failed: %d\r\n", (int)err);
        return false;
    }

    printf("[INIT] UART2 started: %d 8N1, TX=GPIO%d, RX=GPIO%d\r\n",
           GW_UART2_BAUDRATE, (int)GW_UART2_TX_PIN, (int)GW_UART2_RX_PIN);
    return true;
}

bool gateway_start(void)
{
    g_state_mutex = xSemaphoreCreateMutex();
    if (g_state_mutex == NULL) {
        printf("[ERR] Failed to create state mutex\r\n");
        return false;
    }

    memset(&g_state, 0, sizeof(g_state));
    /* ICD v3.0 section 5 rule 2: default active master at boot is H7 */
    g_state.active_master_node = MINIROVER_CAN_ESP32_DIAG_ACTIVE_MASTER_NODE_NODE_H7_CHOICE;
    g_state.last_master_cmd_ms = gw_now_ms();

    if (!gw_init_twai() || !gw_init_uart2()) {
        return false;
    }

    BaseType_t ok1 = xTaskCreatePinnedToCore(
        task_can2uart, "T_ESP_CAN2UART", GW_TASK_STACK_CAN2UART, NULL,
        GW_TASK_PRIO_CAN2UART, NULL, 1);

    BaseType_t ok2 = xTaskCreatePinnedToCore(
        task_uart2can, "T_ESP_UART2CAN", GW_TASK_STACK_UART2CAN, NULL,
        GW_TASK_PRIO_UART2CAN, NULL, 1);

    BaseType_t ok3 = xTaskCreatePinnedToCore(
        task_diag, "T_ESP_Diag", GW_TASK_STACK_DIAG, NULL,
        GW_TASK_PRIO_DIAG, NULL, 0);

    BaseType_t ok4 = xTaskCreatePinnedToCore(
        task_bt_joy, "T_ESP_BT_Joy", GW_TASK_STACK_BT_JOY, NULL,
        GW_TASK_PRIO_BT_JOY, NULL, 0);

    if ((ok1 != pdPASS) || (ok2 != pdPASS) || (ok3 != pdPASS) || (ok4 != pdPASS)) {
        printf("[ERR] Failed to create one or more gateway tasks\r\n");
        return false;
    }

    if (!ble_joystick_start()) {
        printf("[WARN] BLE HID host failed to start (CAN-UART bridge still active)\r\n");
    }

    printf("[INIT] MiniRover ESP32-S3 Gateway & BLE Host ready (ICD v5.0)\r\n");
    return true;
}

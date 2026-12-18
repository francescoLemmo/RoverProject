/**
 * @file    app_freertos.c
 * @brief   FreeRTOS bring-up tasks for STM32H725IGT6 primary supervisor
 *          (ICD v5.0 section 8.2): T_H7_CAN_Rx (EXTI1 PB1) and T_H7_Health
 *          (100 ms base, 200 ms CAN_H7_DIAG 0x519 TX, 1 Hz VCP diagnostics).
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

/* Includes ------------------------------------------------------------------*/
#include "FreeRTOS.h"
#include "task.h"
#include "cmsis_os.h"

#include <stdio.h>
#include <string.h>

#include "main.h"
#include "spi.h"
#include "adc.h"
#include "mcp2515.h"
#include "rover_protocol.h"

/* Private defines -----------------------------------------------------------*/
#define H7_HEALTH_PERIOD_MS       (100U)   /**< T_H7_Health base period (ICD v5.0 §8.2) [ms] */
#define H7_DIAG_TX_DIVIDER        (2U)     /**< 2 * 100 ms = 200 ms -> 0x519 CAN_H7_DIAG */
#define H7_VCP_LOG_DIVIDER        (10U)    /**< 10 * 100 ms = 1000 ms VCP status line */
#define H7_CAN_RX_FLAG_IRQ        (1U << 0)/**< Thread flag set by PB1 EXTI1 ISR */
#define H7_CAN_RX_FALLBACK_MS     (50U)    /**< Safety poll timeout in case INT stayed LOW */

/* Private types -------------------------------------------------------------*/

/** @brief Lightweight sequence-counter tracker for a single CAN ID. */
typedef struct {
  bool     initialized;
  uint8_t  prev_seq;
  uint32_t rx_count;
  uint32_t last_tick_ms;
} SeqTracker_t;

/** @brief Snapshot of latest verified CAN RX frames for 1 Hz VCP logging. */
typedef struct {
  uint32_t                          total_rx_ok;
  uint32_t                          total_crc_err;
  uint32_t                          total_seq_err;
  uint16_t                          last_rx_id;
  SeqTracker_t                      g4_diag_seq;
  struct minirover_can_g4_diag_t    g4_diag;
  SeqTracker_t                      esp32_diag_seq;
  struct minirover_can_esp32_diag_t esp32_diag;
  SeqTracker_t                      g4_sonars_seq;
  struct minirover_can_g4_sonars_t  g4_sonars;
} H7CanSnapshot_t;

/* Private variables ---------------------------------------------------------*/
static MCP2515_Handle_t g_mcp2515 = {
  .hspi           = &hspi5,
  .cs_port        = PD10_SHRD_SPI5_CS_GPIO_Port,
  .cs_pin         = PD10_SHRD_SPI5_CS_Pin,
  .spi_timeout_ms = 20U
};

static volatile uint32_t g_exti1_irq_count = 0U;
static volatile bool     g_mcp_online      = false;
static volatile uint8_t  g_can_err_cnt     = 0U;
static volatile uint32_t g_tx_ok_count     = 0U;
static volatile uint32_t g_tx_err_count    = 0U;
static H7CanSnapshot_t   g_can_snap        = {0};

static osMutexId_t  g_spi5_mutex   = NULL;
static osThreadId_t g_can_rx_task  = NULL;
static osThreadId_t g_health_task  = NULL;

static const osMutexAttr_t g_spi5_mutex_attr = {
  .name      = "SPI5_MCP2515_Mtx",
  .attr_bits = osMutexPrioInherit
};

static const osThreadAttr_t g_can_rx_attr = {
  .name       = "T_H7_CAN_Rx",
  .priority   = (osPriority_t)osPriorityHigh,
  .stack_size = 512U * 4U
};

static const osThreadAttr_t g_health_attr = {
  .name       = "T_H7_Health",
  .priority   = (osPriority_t)osPriorityBelowNormal,
  .stack_size = 512U * 4U
};

/* Private function prototypes -----------------------------------------------*/
static void StartTask_H7_CAN_Rx(void *argument);
static void StartTask_H7_Health(void *argument);
static bool seq_accept(SeqTracker_t *trk, uint8_t new_seq, uint32_t now_ms);
static void process_rx_frame(const MCP2515_Frame_t *frame, uint32_t now_ms);
static bool bringup_mcp2515_with_selftest(void);

/* Public entry points -------------------------------------------------------*/

/**
 * @brief Run startup MCP2515 loopback self-test and create FreeRTOS objects.
 */
void MX_FREERTOS_Init(void)
{
  printf("\r\n====================================================\r\n");
  printf("[H7] STM32H725IGT6 Supervisor Bring-up (ICD v5.0)\r\n");
  printf("[H7] SPI5: PJ10(19) PJ11(21) PK0(23) CS=PD10(24)\r\n");
  printf("[H7] INT : PB1(15) EXTI1  | J1 UART4/PE15: High-Z\r\n");
  printf("====================================================\r\n");

  g_mcp_online = bringup_mcp2515_with_selftest();

  g_spi5_mutex  = osMutexNew(&g_spi5_mutex_attr);
  g_can_rx_task = osThreadNew(StartTask_H7_CAN_Rx, NULL, &g_can_rx_attr);
  g_health_task = osThreadNew(StartTask_H7_Health, NULL, &g_health_attr);

  if ((g_spi5_mutex == NULL) || (g_can_rx_task == NULL) || (g_health_task == NULL))
  {
    Error_Handler();
  }
}

/* EXTI Callback -------------------------------------------------------------*/

/**
 * @brief HAL GPIO EXTI callback for PB1 (HW-184 MCP2515 active-LOW INT).
 * @param GPIO_Pin Triggered GPIO pin mask.
 */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
  if (GPIO_Pin == PB1_CAN_INT_Pin)
  {
    g_exti1_irq_count++;
    if (g_can_rx_task != NULL)
    {
      (void)osThreadFlagsSet(g_can_rx_task, H7_CAN_RX_FLAG_IRQ);
    }
  }
}

/* FreeRTOS Safety Hooks -----------------------------------------------------*/

void vApplicationStackOverflowHook(TaskHandle_t xTask, char *pcTaskName)
{
  (void)xTask;
  (void)pcTaskName;
  H7_LED_RED_ON();
  taskDISABLE_INTERRUPTS();
  for (;;)
  {
  }
}

void vApplicationMallocFailedHook(void)
{
  H7_LED_RED_ON();
  taskDISABLE_INTERRUPTS();
  for (;;)
  {
  }
}

/* Private helper implementations --------------------------------------------*/

static bool bringup_mcp2515_with_selftest(void)
{
  bool exti_ok = false;
  MCP2515_Status_t ret;
  MCP2515_Diag_t diag = {0};

  ret = MCP2515_SelfTestLoopback(&g_mcp2515, &g_exti1_irq_count, &exti_ok);
  if (ret != MCP2515_OK)
  {
    (void)MCP2515_ReadDiag(&g_mcp2515, &diag);
    H7_LED_RED_ON();
    printf("[H7][FAIL] MCP2515 loopback failed (err=%d, CANSTAT=0x%02X).\r\n",
           (int)ret, diag.canstat);
    printf("           Check: HW-184 VCC=5V, GND, SPI5 (19/21/23/24), MISO divider.\r\n");
    return false;
  }

  printf("[H7][PASS] MCP2515 SPI5 + Loopback OK! PB1 EXTI1=%s (irqs=%lu)\r\n",
         exti_ok ? "FIRED" : "NOT_DETECTED (check Pin 15 / INT divider)",
         (unsigned long)g_exti1_irq_count);

  ret = MCP2515_Init(&g_mcp2515, MCP2515_MODE_NORMAL);
  if (ret != MCP2515_OK)
  {
    H7_LED_RED_ON();
    printf("[H7][FAIL] MCP2515 failed to enter NORMAL mode (err=%d).\r\n", (int)ret);
    return false;
  }

  H7_LED_RED_OFF();
  H7_LED_YEL_ON();
  printf("[H7][OK]   MCP2515 LIVE in NORMAL mode (250 kbps, 8 MHz, SP 75%%).\r\n");
  return true;
}

static bool seq_accept(SeqTracker_t *trk, uint8_t new_seq, uint32_t now_ms)
{
  if (!trk->initialized)
  {
    trk->initialized  = true;
    trk->prev_seq     = new_seq;
    trk->last_tick_ms = now_ms;
    trk->rx_count++;
    return true;
  }

  if (rover_seq_is_fresh(new_seq, trk->prev_seq))
  {
    trk->prev_seq     = new_seq;
    trk->last_tick_ms = now_ms;
    trk->rx_count++;
    return true;
  }

  return false;
}

static void process_rx_frame(const MCP2515_Frame_t *frame, uint32_t now_ms)
{
  uint8_t calc_crc;

  /* Every MiniRover CAN frame has at least [seq_cnt, crc8] (ICD v5.0 §4.2) */
  if (frame->dlc < 2U)
  {
    return;
  }

  calc_crc = rover_crc8_can_compute(frame->std_id, frame->data, (uint8_t)(frame->dlc - 1U));
  if (calc_crc != frame->data[frame->dlc - 1U])
  {
    g_can_snap.total_crc_err++;
    if (g_can_err_cnt < 255U)
    {
      g_can_err_cnt++;
    }
    return;
  }

  g_can_snap.total_rx_ok++;
  g_can_snap.last_rx_id = frame->std_id;
  H7_LED_GREEN_TOG();

  switch (frame->std_id)
  {
    case MINIROVER_CAN_G4_DIAG_FRAME_ID:
      if (frame->dlc == MINIROVER_CAN_G4_DIAG_LENGTH)
      {
        struct minirover_can_g4_diag_t msg;
        if (minirover_can_g4_diag_unpack(&msg, frame->data, frame->dlc) == 0)
        {
          if (seq_accept(&g_can_snap.g4_diag_seq, msg.seq_cnt, now_ms))
          {
            g_can_snap.g4_diag = msg;
          }
          else
          {
            g_can_snap.total_seq_err++;
          }
        }
      }
      break;

    case MINIROVER_CAN_ESP32_DIAG_FRAME_ID:
      if (frame->dlc == MINIROVER_CAN_ESP32_DIAG_LENGTH)
      {
        struct minirover_can_esp32_diag_t msg;
        if (minirover_can_esp32_diag_unpack(&msg, frame->data, frame->dlc) == 0)
        {
          if (seq_accept(&g_can_snap.esp32_diag_seq, msg.seq_cnt, now_ms))
          {
            g_can_snap.esp32_diag = msg;
          }
          else
          {
            g_can_snap.total_seq_err++;
          }
        }
      }
      break;

    case MINIROVER_CAN_G4_SONARS_FRAME_ID:
      if (frame->dlc == MINIROVER_CAN_G4_SONARS_LENGTH)
      {
        struct minirover_can_g4_sonars_t msg;
        if (minirover_can_g4_sonars_unpack(&msg, frame->data, frame->dlc) == 0)
        {
          if (seq_accept(&g_can_snap.g4_sonars_seq, msg.seq_cnt, now_ms))
          {
            g_can_snap.g4_sonars = msg;
          }
          else
          {
            g_can_snap.total_seq_err++;
          }
        }
      }
      break;

    default:
      break;
  }
}

/* FreeRTOS Tasks ------------------------------------------------------------*/

/**
 * @brief Sporadic CAN RX task woken by PB1 EXTI1 (priority High, ICD v5.0 §8.2).
 */
static void StartTask_H7_CAN_Rx(void *argument)
{
  (void)argument;
  MCP2515_Frame_t frame;

  for (;;)
  {
    /* Wait for EXTI1 notification or fallback safety timeout */
    (void)osThreadFlagsWait(H7_CAN_RX_FLAG_IRQ, osFlagsWaitAny, H7_CAN_RX_FALLBACK_MS);

    if (!g_mcp_online)
    {
      continue;
    }

    /* Drain all pending frames so active-LOW INT always returns HIGH */
    for (;;)
    {
      MCP2515_Status_t ret;

      if (osMutexAcquire(g_spi5_mutex, 20U) != osOK)
      {
        break;
      }
      ret = MCP2515_ReadFrame(&g_mcp2515, &frame);
      (void)osMutexRelease(g_spi5_mutex);

      if (ret == MCP2515_OK)
      {
        process_rx_frame(&frame, osKernelGetTickCount());
      }
      else
      {
        break;
      }
    }
  }
}

/**
 * @brief Periodic Health & Diagnostics task (100 ms base, 200 ms 0x519 TX).
 */
static void StartTask_H7_Health(void *argument)
{
  (void)argument;
  uint32_t next_wake = osKernelGetTickCount();
  uint32_t cycle_cnt = 0U;
  uint8_t  diag_seq  = 0U;

  for (;;)
  {
    next_wake += H7_HEALTH_PERIOD_MS;
    (void)osDelayUntil(next_wake);
    cycle_cnt++;

    /* Auto-retry MCP2515 bring-up once per second if it failed at boot */
    if (!g_mcp_online)
    {
      if ((cycle_cnt % H7_VCP_LOG_DIVIDER) == 0U)
      {
        if (osMutexAcquire(g_spi5_mutex, 50U) == osOK)
        {
          g_mcp_online = bringup_mcp2515_with_selftest();
          (void)osMutexRelease(g_spi5_mutex);
        }
      }
      continue;
    }

    /* Transmit 0x519 CAN_H7_DIAG every 200 ms (ICD v5.0 section 4.1) */
    if ((cycle_cnt % H7_DIAG_TX_DIVIDER) == 0U)
    {
      uint8_t vbat_dv = H7_ADC3_ReadVbatDeciVolt();
      struct minirover_can_h7_diag_t msg;
      MCP2515_Frame_t tx_frame = {0};
      MCP2515_Status_t tx_ret;

      (void)minirover_can_h7_diag_init(&msg);
      msg.vbat        = vbat_dv;
      msg.vbat_low    = (vbat_dv > 0U && vbat_dv < ROVER_VBAT_LOW_DV)  ? 1U : 0U;
      msg.vbat_crit   = (vbat_dv > 0U && vbat_dv < ROVER_VBAT_CRIT_DV) ? 1U : 0U;
      msg.imu_h7_ok   = 0U; /* Phase 2: set 1 once LSM6DSV16BX task is active */
      msg.sd_ok       = 0U;
      msg.can_err_cnt = g_can_err_cnt;
      msg.seq_cnt     = diag_seq++;
      msg.crc8        = 0U;

      tx_frame.std_id = MINIROVER_CAN_H7_DIAG_FRAME_ID;
      tx_frame.dlc    = MINIROVER_CAN_H7_DIAG_LENGTH;
      (void)minirover_can_h7_diag_pack(tx_frame.data, &msg, sizeof(tx_frame.data));
      tx_frame.data[MINIROVER_CAN_H7_DIAG_LENGTH - 1U] =
          rover_crc8_can_compute(tx_frame.std_id,
                                 tx_frame.data,
                                 (uint8_t)(MINIROVER_CAN_H7_DIAG_LENGTH - 1U));

      if (osMutexAcquire(g_spi5_mutex, 20U) == osOK)
      {
        tx_ret = MCP2515_SendFrame(&g_mcp2515, &tx_frame);
        (void)osMutexRelease(g_spi5_mutex);

        if (tx_ret == MCP2515_OK)
        {
          g_tx_ok_count++;
        }
        else
        {
          g_tx_err_count++;
          if (g_can_err_cnt < 255U)
          {
            g_can_err_cnt++;
          }
        }
      }
    }

    /* Print 1 Hz diagnostic summary on USART3 VCP */
    if ((cycle_cnt % H7_VCP_LOG_DIVIDER) == 0U)
    {
      MCP2515_Diag_t diag = {0};
      uint8_t vbat_dv = H7_ADC3_ReadVbatDeciVolt();

      if (osMutexAcquire(g_spi5_mutex, 20U) == osOK)
      {
        (void)MCP2515_ReadDiag(&g_mcp2515, &diag);
        if ((diag.eflg & 0xC0U) != 0U)
        {
          (void)MCP2515_ClearErrors(&g_mcp2515);
        }
        (void)osMutexRelease(g_spi5_mutex);
      }

      H7_LED_YEL_TOG();
      printf("[H7] VBAT=%u.%uV | TX=%lu(err=%lu) RX=%lu(crc=%lu,seq=%lu) IRQ=%lu | "
             "STAT=0x%02X EFLG=0x%02X TEC=%u REC=%u\r\n",
             (unsigned)(vbat_dv / 10U), (unsigned)(vbat_dv % 10U),
             (unsigned long)g_tx_ok_count, (unsigned long)g_tx_err_count,
             (unsigned long)g_can_snap.total_rx_ok,
             (unsigned long)g_can_snap.total_crc_err,
             (unsigned long)g_can_snap.total_seq_err,
             (unsigned long)g_exti1_irq_count,
             diag.canstat, diag.eflg, diag.tec, diag.rec);

      if (g_can_snap.g4_diag_seq.initialized || g_can_snap.esp32_diag_seq.initialized)
      {
        printf("     G4(0x50A): T=%d.%02dC st=%u cnt=%lu | "
               "ESP(0x513): g0=%u master=%u ble=%u cnt=%lu | "
               "SONAR(0x412): L=%u F=%u R=%u\r\n",
               (int)(g_can_snap.g4_diag.temp_g4 / 100),
               (int)((g_can_snap.g4_diag.temp_g4 < 0 ? -g_can_snap.g4_diag.temp_g4 : g_can_snap.g4_diag.temp_g4) % 100),
               (unsigned)g_can_snap.g4_diag.thermal_state,
               (unsigned long)g_can_snap.g4_diag_seq.rx_count,
               (unsigned)g_can_snap.esp32_diag.g0_alive,
               (unsigned)g_can_snap.esp32_diag.active_master_node,
               (unsigned)g_can_snap.esp32_diag.bt_joy_connected,
               (unsigned long)g_can_snap.esp32_diag_seq.rx_count,
               (unsigned)g_can_snap.g4_sonars.sonar_left_cm,
               (unsigned)g_can_snap.g4_sonars.sonar_front_cm,
               (unsigned)g_can_snap.g4_sonars.sonar_right_cm);
      }
    }
  }
}

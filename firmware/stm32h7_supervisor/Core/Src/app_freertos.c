/**
 * @file    app_freertos.c
 * @brief   Full 7-task FreeRTOS architecture for STM32H725IGT6 Primary
 *          Supervisor (ICD v5.0 section 8.2):
 *            7: T_H7_Emergency  (sporadic, D=10 ms, 0x009 immediate + 20 ms repeat)
 *            6: T_H7_CAN_Rx     (EXTI1 PB1, D=10 ms, decodes all 10 RX CAN IDs)
 *            5: T_H7_MEMS       (T=20 ms, D=15 ms, 0x311 @ 25 Hz -> unblocks Supervisor)
 *            4: T_H7_Supervisor (event-driven by MEMS, D=20 ms, 0x109 + 0x209)
 *            3: T_H7_ToF_Percep (T=50 ms, D=50 ms, 0x419)
 *            2: T_H7_Health     (T=100 ms, VBAT 1.0 s low / 0.3 s crit, 0x519 @ 200 ms)
 *            1: T_H7_SDLog      (T=200 ms, ring-buffer logger, safe-suspend in EMERGENCY)
 * @author  Team ConFiG
 * @date    2026-12-18
 *
 * @note    Manually written module (not auto-generated).
 *          Supports #ifdef RTSA_STUB_MODE and DWT->CYCCNT WCET instrumentation.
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
#include "h7_state.h"
#include "h7_supervisor_sf.h"
#include "rtsa_trace.h"
#include "rover_protocol.h"

/* Private defines -----------------------------------------------------------*/
#define H7_MEMS_PERIOD_MS         (20U)    /**< T_H7_MEMS 50 Hz producer (ICD v5.0 §8.2) */
#define H7_TOF_PERIOD_MS          (50U)    /**< T_H7_ToF_Percep period [ms] */
#define H7_HEALTH_PERIOD_MS       (100U)   /**< T_H7_Health base period [ms] */
#define H7_SDLOG_PERIOD_MS        (200U)   /**< T_H7_SDLog period [ms] */
#define H7_ESTOP_REPEAT_MS        (20U)    /**< 0x009 repeat while EMERGENCY active (§4.2) */

#define H7_DIAG_TX_DIVIDER        (2U)     /**< 2 * 100 ms = 200 ms -> 0x519 CAN_H7_DIAG */
#define H7_VCP_LOG_DIVIDER        (10U)    /**< 10 * 100 ms = 1000 ms VCP status line */

#define H7_VBAT_LOW_CYCLES        (ROVER_VBAT_LOW_DUR_MS / H7_HEALTH_PERIOD_MS)  /**< 10 * 100 ms = 1.0 s */
#define H7_VBAT_CRIT_CYCLES       (ROVER_VBAT_CRIT_DUR_MS / H7_HEALTH_PERIOD_MS) /**< 3 * 100 ms = 0.3 s */

/* Thread notification flags */
#define H7_FLAG_CAN_RX_IRQ        (1U << 0)
#define H7_FLAG_MEMS_READY        (1U << 0)
#define H7_FLAG_EMERG_TRIGGER     (1U << 0)
#define H7_FLAG_EMERG_CLEAR       (1U << 1)

/* System mode EventGroup flags (safe-point suspend for T_H7_SDLog, §8) */
#define H7_EV_LOG_ALLOWED         (1U << 0)

#define H7_CAN_RX_FALLBACK_MS     (50U)
#define H7_SUP_FALLBACK_MS        (40U)

#ifdef RTSA_STUB_MODE
#define WCET_STUB_EMERGENCY_US    (150U)
#define WCET_STUB_CAN_RX_US       (300U)
#define WCET_STUB_MEMS_US         (800U)
#define WCET_STUB_SUPERVISOR_US   (600U)
#define WCET_STUB_TOF_US          (1200U)
#define WCET_STUB_HEALTH_US       (250U)
#define WCET_STUB_SDLOG_US        (400U)
#endif

/* Global WCET statistics array ----------------------------------------------*/
volatile H7_WcetStat_t g_h7_wcet[H7_TASK_COUNT] = {0};

/* Private variables ---------------------------------------------------------*/
static MCP2515_Handle_t g_mcp2515 = {
  .hspi           = &hspi5,
  .cs_port        = PD10_SHRD_SPI5_CS_GPIO_Port,
  .cs_pin         = PD10_SHRD_SPI5_CS_Pin,
  .spi_timeout_ms = 20U
};

static volatile uint32_t g_exti1_irq_count  = 0U;
static volatile bool     g_mcp_online       = false;
static volatile uint32_t g_tx_ok_count      = 0U;
static volatile uint32_t g_tx_err_count     = 0U;

static volatile uint8_t  g_emerg_active     = 0U;
static volatile uint8_t  g_emerg_reason     = MINIROVER_CAN_H7_ESTOP_STOP_REASON_STOP_NONE_CHOICE;
static volatile uint8_t  g_emerg_hard_lock  = 0U;
static volatile uint32_t g_rearm_grace_until_ms = 0U;
static uint8_t           g_act_cmd_seq      = 0U; /**< Shared 0x209 seq_cnt (T_H7_Emergency & T_H7_Supervisor) */

static H7_Supervisor_Ctx_t g_sup_ctx;
static H7_Supervisor_Out_t g_last_sup_out;

/* RTOS handles */
static osMutexId_t      g_spi5_mutex   = NULL;
static osEventFlagsId_t g_mode_events  = NULL;
static osThreadId_t     g_t_emergency  = NULL;
static osThreadId_t     g_t_can_rx     = NULL;
static osThreadId_t     g_t_mems       = NULL;
static osThreadId_t     g_t_supervisor = NULL;
static osThreadId_t     g_t_tof        = NULL;
static osThreadId_t     g_t_health     = NULL;
static osThreadId_t     g_t_sdlog      = NULL;

static const osMutexAttr_t g_spi5_mutex_attr = {
  .name      = "SPI5_MCP2515_Mtx",
  .attr_bits = osMutexPrioInherit
};

/* Deadline Monotonic priorities matching ICD v5.0 section 8.2 (prio 7 -> 1) */
static const osThreadAttr_t g_attr_emergency  = { .name = "T_H7_Emergency",  .priority = (osPriority_t)osPriorityRealtime,    .stack_size = 384U * 4U };
static const osThreadAttr_t g_attr_can_rx     = { .name = "T_H7_CAN_Rx",     .priority = (osPriority_t)osPriorityHigh,        .stack_size = 512U * 4U };
static const osThreadAttr_t g_attr_mems       = { .name = "T_H7_MEMS",       .priority = (osPriority_t)osPriorityAboveNormal, .stack_size = 512U * 4U };
static const osThreadAttr_t g_attr_supervisor = { .name = "T_H7_Supervisor", .priority = (osPriority_t)osPriorityNormal,      .stack_size = 512U * 4U };
static const osThreadAttr_t g_attr_tof        = { .name = "T_H7_ToF_Percep", .priority = (osPriority_t)osPriorityBelowNormal, .stack_size = 512U * 4U };
static const osThreadAttr_t g_attr_health     = { .name = "T_H7_Health",     .priority = (osPriority_t)osPriorityLow3,        .stack_size = 512U * 4U };
static const osThreadAttr_t g_attr_sdlog      = { .name = "T_H7_SDLog",      .priority = (osPriority_t)osPriorityLow,         .stack_size = 384U * 4U };

/* Private function prototypes -----------------------------------------------*/
static void StartTask_H7_Emergency(void *argument);
static void StartTask_H7_CAN_Rx(void *argument);
static void StartTask_H7_MEMS(void *argument);
static void StartTask_H7_Supervisor(void *argument);
static void StartTask_H7_ToF_Percep(void *argument);
static void StartTask_H7_Health(void *argument);
static void StartTask_H7_SDLog(void *argument);

static bool bringup_mcp2515_with_selftest(void);
static bool can_tx_with_crc(uint16_t can_id, uint8_t dlc, uint8_t *payload);
static uint8_t next_act_cmd_seq(void);
static void trigger_emergency(uint8_t reason, uint8_t hard_lock);

/* Public entry point --------------------------------------------------------*/

/**
 * @brief Initialize DWT cycle counter, Global State, MCP2515, and all 7 tasks.
 */
void MX_FREERTOS_Init(void)
{
  RTSA_DwtInit();
  H7_State_Init();
  H7_Supervisor_Init(&g_sup_ctx);
  memset(&g_last_sup_out, 0, sizeof(g_last_sup_out));

  printf("\r\n====================================================\r\n");
  printf("[H7] STM32H725IGT6 Primary Supervisor (ICD v5.0)\r\n");
  printf("[H7] SPI5: PJ10(19) PJ11(21) PK0(23) CS=PD10(24)\r\n");
  printf("[H7] INT : PB1(15) EXTI1  | J1 UART4/PE15: High-Z\r\n");
#ifdef RTSA_STUB_MODE
  printf("[H7] Build mode: RTSA_STUB_MODE enabled\r\n");
#endif
  printf("====================================================\r\n");

  g_mcp_online = bringup_mcp2515_with_selftest();

  g_spi5_mutex  = osMutexNew(&g_spi5_mutex_attr);
  g_mode_events = osEventFlagsNew(NULL);
  if (g_mode_events != NULL)
  {
    (void)osEventFlagsSet(g_mode_events, H7_EV_LOG_ALLOWED);
  }

  g_t_emergency  = osThreadNew(StartTask_H7_Emergency,  NULL, &g_attr_emergency);
  g_t_can_rx     = osThreadNew(StartTask_H7_CAN_Rx,     NULL, &g_attr_can_rx);
  g_t_mems       = osThreadNew(StartTask_H7_MEMS,       NULL, &g_attr_mems);
  g_t_supervisor = osThreadNew(StartTask_H7_Supervisor, NULL, &g_attr_supervisor);
  g_t_tof        = osThreadNew(StartTask_H7_ToF_Percep, NULL, &g_attr_tof);
  g_t_health     = osThreadNew(StartTask_H7_Health,     NULL, &g_attr_health);
  g_t_sdlog      = osThreadNew(StartTask_H7_SDLog,      NULL, &g_attr_sdlog);

  if ((g_spi5_mutex == NULL) || (g_mode_events == NULL) ||
      (g_t_emergency == NULL) || (g_t_can_rx == NULL) ||
      (g_t_mems == NULL) || (g_t_supervisor == NULL) ||
      (g_t_tof == NULL) || (g_t_health == NULL) || (g_t_sdlog == NULL))
  {
    Error_Handler();
  }
}

/* EXTI Callback -------------------------------------------------------------*/

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
  if (GPIO_Pin == PB1_CAN_INT_Pin)
  {
    g_exti1_irq_count++;
    if (g_t_can_rx != NULL)
    {
      (void)osThreadFlagsSet(g_t_can_rx, H7_FLAG_CAN_RX_IRQ);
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

/* Private helpers -----------------------------------------------------------*/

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

static bool can_tx_with_crc(uint16_t can_id, uint8_t dlc, uint8_t *payload)
{
  MCP2515_Frame_t frame = {0};
  MCP2515_Status_t ret;

  if (!g_mcp_online || (dlc < 2U) || (dlc > CAN_MAX_DLC))
  {
    return false;
  }

  payload[dlc - 1U] = rover_crc8_can_compute(can_id, payload, (uint8_t)(dlc - 1U));
  frame.std_id = can_id;
  frame.dlc    = dlc;
  memcpy(frame.data, payload, dlc);

  if (osMutexAcquire(g_spi5_mutex, 15U) != osOK)
  {
    return false;
  }
  ret = MCP2515_SendFrame(&g_mcp2515, &frame);
  (void)osMutexRelease(g_spi5_mutex);

  if (ret == MCP2515_OK)
  {
    g_tx_ok_count++;
    return true;
  }

  g_tx_err_count++;
  H7_State_IncCanErr();
  return false;
}

static uint8_t next_act_cmd_seq(void)
{
  uint8_t seq;
  taskENTER_CRITICAL();
  seq = g_act_cmd_seq++;
  taskEXIT_CRITICAL();
  return seq;
}

static void trigger_emergency(uint8_t reason, uint8_t hard_lock)
{
  if (g_emerg_reason == MINIROVER_CAN_H7_ESTOP_STOP_REASON_STOP_NONE_CHOICE)
  {
    g_emerg_reason = reason;
  }
  if (hard_lock != 0U)
  {
    g_emerg_hard_lock = 1U;
  }
  g_emerg_active = 1U;
  if (g_t_emergency != NULL)
  {
    (void)osThreadFlagsSet(g_t_emergency, H7_FLAG_EMERG_TRIGGER);
  }
}

/* ============================================================================
 * 7 FreeRTOS Tasks (ICD v5.0 section 8.2)
 * ==========================================================================*/

/**
 * @brief Prio 7 (Sporadic, D=10 ms): emits 0x009 CAN_H7_ESTOP immediately and
 *        repeats every 20 ms while EMERGENCY is active; forces v_ref=0 on 0x209
 *        and safe-suspends T_H7_SDLog via EventGroup.
 */
static void StartTask_H7_Emergency(void *argument)
{
  (void)argument;
  uint8_t estop_seq = 0U;

  for (;;)
  {
    uint32_t wait_ms = g_emerg_active ? H7_ESTOP_REPEAT_MS : osWaitForever;
    uint32_t flags   = osThreadFlagsWait(H7_FLAG_EMERG_TRIGGER | H7_FLAG_EMERG_CLEAR,
                                         osFlagsWaitAny, wait_ms);
    uint32_t t0      = RTSA_DwtNow();

    if (((flags & 0x80000000U) == 0U) && ((flags & H7_FLAG_EMERG_CLEAR) != 0U))
    {
      g_emerg_active    = 0U;
      g_emerg_reason    = MINIROVER_CAN_H7_ESTOP_STOP_REASON_STOP_NONE_CHOICE;
      g_emerg_hard_lock = 0U;
      H7_LED_RED_OFF();
      (void)osEventFlagsSet(g_mode_events, H7_EV_LOG_ALLOWED);
      RTSA_RecordWcet(H7_TASK_EMERGENCY, t0);
      continue;
    }

    if (g_emerg_active)
    {
      uint8_t buf[CAN_MAX_DLC];
      struct minirover_can_h7_estop_t estop_msg;
      struct minirover_can_h7_actuation_cmd_t act_msg;

      /* Safe-point suspend T_H7_SDLog (never async vTaskSuspend, ICD v5.0 §8) */
      (void)osEventFlagsClear(g_mode_events, H7_EV_LOG_ALLOWED);
      H7_LED_RED_ON();

#ifdef RTSA_STUB_MODE
      RTSA_BusyWaitUs(WCET_STUB_EMERGENCY_US);
#endif

      (void)minirover_can_h7_estop_init(&estop_msg);
      estop_msg.stop_reason = g_emerg_reason;
      estop_msg.hard_lock   = g_emerg_hard_lock;
      estop_msg.seq_cnt     = estop_seq++;
      (void)minirover_can_h7_estop_pack(buf, &estop_msg, sizeof(buf));
      (void)can_tx_with_crc(MINIROVER_CAN_H7_ESTOP_FRAME_ID, MINIROVER_CAN_H7_ESTOP_LENGTH, buf);

      /* Force v_ref = 0, w_ref = 0, enable_motors = 0 on 0x209 */
      (void)minirover_can_h7_actuation_cmd_init(&act_msg);
      act_msg.sys_mode      = MINIROVER_CAN_H7_ACTUATION_CMD_SYS_MODE_SYS_MODE_EMERGENCY_CHOICE;
      act_msg.derating_lvl  = MINIROVER_CAN_H7_ACTUATION_CMD_DERATING_LVL_DERATING_STOP_CHOICE;
      act_msg.maneuver_cmd  = MINIROVER_CAN_H7_ACTUATION_CMD_MANEUVER_CMD_CMD_STOP_CHOICE;
      act_msg.v_ref         = 0;
      act_msg.w_ref         = 0;
      act_msg.enable_motors = 0U;
      act_msg.seq_cnt       = next_act_cmd_seq();
      (void)minirover_can_h7_actuation_cmd_pack(buf, &act_msg, sizeof(buf));
      (void)can_tx_with_crc(MINIROVER_CAN_H7_ACTUATION_CMD_FRAME_ID, MINIROVER_CAN_H7_ACTUATION_CMD_LENGTH, buf);
    }

    RTSA_RecordWcet(H7_TASK_EMERGENCY, t0);
  }
}

/**
 * @brief Prio 6 (Sporadic EXTI1 PB1, D=10 ms): drains MCP2515 RXB0/RXB1,
 *        validates CRC-8 + seq_cnt, updates Global State, wakes Emergency.
 */
static void StartTask_H7_CAN_Rx(void *argument)
{
  (void)argument;
  MCP2515_Frame_t frame;

  for (;;)
  {
    (void)osThreadFlagsWait(H7_FLAG_CAN_RX_IRQ, osFlagsWaitAny, H7_CAN_RX_FALLBACK_MS);
    if (!g_mcp_online)
    {
      continue;
    }

    uint32_t t0 = RTSA_DwtNow();
#ifdef RTSA_STUB_MODE
    RTSA_BusyWaitUs(WCET_STUB_CAN_RX_US);
#endif

    for (;;)
    {
      MCP2515_Status_t ret;
      if (osMutexAcquire(g_spi5_mutex, 15U) != osOK)
      {
        break;
      }
      ret = MCP2515_ReadFrame(&g_mcp2515, &frame);
      (void)osMutexRelease(g_spi5_mutex);

      if (ret != MCP2515_OK)
      {
        break;
      }

      uint32_t rx_now = osKernelGetTickCount();
      H7_IngestResult_t ing = H7_State_IngestCanFrame(&frame, rx_now);
      if (ing.accepted)
      {
        H7_LED_GREEN_TOG();
        if (ing.urgent_estop)
        {
          bool in_rearm_grace = (frame.std_id == MINIROVER_CAN_G4_ESTOP_FRAME_ID) &&
                                (ing.estop_hard_lock == 0U) &&
                                ((int32_t)(rx_now - g_rearm_grace_until_ms) < 0);
          if (!in_rearm_grace)
          {
            trigger_emergency(ing.estop_reason, ing.estop_hard_lock);
          }
        }
      }
    }

    RTSA_RecordWcet(H7_TASK_CAN_RX, t0);
  }
}

/**
 * @brief Prio 5 (Periodic 20 ms, D=15 ms): sole 20 ms timer producer on H7.
 *        Samples LSM6DSV16BX + LIS2MDL + MotionEC (50 Hz), sends 0x311 at 25 Hz,
 *        and synchronously unblocks T_H7_Supervisor via Task Notification.
 */
static void StartTask_H7_MEMS(void *argument)
{
  (void)argument;
  uint32_t next_wake = osKernelGetTickCount();
  uint32_t cycle     = 0U;
  uint8_t  imu_seq   = 0U;

  for (;;)
  {
    next_wake += H7_MEMS_PERIOD_MS;
    (void)osDelayUntil(next_wake);
    uint32_t t0 = RTSA_DwtNow();
    cycle++;

    H7_LocalMems_t mems = {0};
    mems.updated_tick   = osKernelGetTickCount();

#ifdef RTSA_STUB_MODE
    RTSA_BusyWaitUs(WCET_STUB_MEMS_US);
    mems.imu_ok        = true;
    mems.mag_ok        = true;
    mems.heading_valid = true;
#else
    /* Phase 2 hook: read LSM6DSV16BX + LIS2MDL over I2C1 and run MotionEC */
    mems.imu_ok        = false;
    mems.mag_ok        = false;
    mems.heading_valid = false;
#endif

    H7_State_SetLocalMems(&mems);

    /* Transmit 0x311 CAN_H7_IMU every 2 cycles (40 ms = 25 Hz) when IMU healthy */
    if (mems.imu_ok && ((cycle & 1U) == 0U))
    {
      uint8_t buf[CAN_MAX_DLC];
      struct minirover_can_h7_imu_t msg;
      (void)minirover_can_h7_imu_init(&msg);
      msg.pitch_h7    = mems.pitch_cdeg;
      msg.roll_h7     = mems.roll_cdeg;
      msg.yaw_rate_h7 = mems.yaw_rate_mrads;
      msg.seq_cnt     = imu_seq++;
      (void)minirover_can_h7_imu_pack(buf, &msg, sizeof(buf));
      (void)can_tx_with_crc(MINIROVER_CAN_H7_IMU_FRAME_ID, MINIROVER_CAN_H7_IMU_LENGTH, buf);
    }

    RTSA_RecordWcet(H7_TASK_MEMS, t0);

    /* Precedence chain: unblock T_H7_Supervisor (ICD v5.0 section 8) */
    if (g_t_supervisor != NULL)
    {
      (void)osThreadFlagsSet(g_t_supervisor, H7_FLAG_MEMS_READY);
    }
  }
}

/**
 * @brief Prio 4 (Event-driven by T_H7_MEMS, D=20 ms): builds H7_Supervisor_In_t
 *        from Global State, runs Stateflow-ready H7_Supervisor_Step(), emits
 *        0x109 CAN_H7_CONSENSUS and 0x209 CAN_H7_ACTUATION_CMD.
 */
static void StartTask_H7_Supervisor(void *argument)
{
  (void)argument;
  uint8_t cons_seq = 0U;

  for (;;)
  {
    (void)osThreadFlagsWait(H7_FLAG_MEMS_READY, osFlagsWaitAny, H7_SUP_FALLBACK_MS);
    uint32_t t0 = RTSA_DwtNow();

#ifdef RTSA_STUB_MODE
    RTSA_BusyWaitUs(WCET_STUB_SUPERVISOR_US);
#endif

    H7_GlobalState_t snap;
    H7_State_GetSnapshot(&snap);
    uint32_t now = osKernelGetTickCount();

    H7_Supervisor_In_t in = {0};
    in.now_ms             = now;

    in.joy_fresh          = H7_RxMeta_IsFresh(&snap.joy_meta, now, H7_TIMEOUT_JOYSTICK_MS) ? 1U : 0U;
    in.joy_valid          = snap.joy.joy_valid;
    in.joy_x              = snap.joy.joy_x;
    in.joy_y              = snap.joy.joy_y;
    in.btn_estop          = snap.joy.btn_estop;
    in.btn_rearm          = snap.joy.btn_rearm;

    in.g4_cons_fresh      = H7_RxMeta_IsFresh(&snap.g4_cons_meta, now, H7_TIMEOUT_PARTNER_MS) ? 1U : 0U;
    in.g4_sys_mode        = snap.g4_cons.sys_mode;
    in.g4_derating_lvl    = snap.g4_cons.derating_lvl;
    in.g4_maneuver_cmd    = snap.g4_cons.maneuver_cmd;
    in.g4_v_prop          = snap.g4_cons.v_prop;
    in.g4_w_prop          = snap.g4_cons.w_prop;
    in.g4_estop_active    = H7_RxMeta_IsFresh(&snap.g4_estop_meta, now, H7_TIMEOUT_PARTNER_MS) ? 1U : 0U;
    in.g4_estop_reason    = snap.g4_estop.stop_reason;
    in.g4_estop_hard_lock = snap.g4_estop.hard_lock;
    in.g4_diag_fresh      = H7_RxMeta_IsFresh(&snap.g4_diag_meta, now, H7_TIMEOUT_G4_DIAG_MS) ? 1U : 0U;
    in.g4_thermal_state   = snap.g4_diag.thermal_state;

    in.sonars_fresh       = H7_RxMeta_IsFresh(&snap.sonars_meta, now, H7_TIMEOUT_SONARS_MS) ? 1U : 0U;
    in.sonar_left_cm      = snap.sonars.sonar_left_cm;
    in.sonar_front_cm     = snap.sonars.sonar_front_cm;
    in.sonar_right_cm     = snap.sonars.sonar_right_cm;
    in.sonar_left_valid   = snap.sonars.sonar_left_valid;
    in.sonar_front_valid  = snap.sonars.sonar_front_valid;
    in.sonar_right_valid  = snap.sonars.sonar_right_valid;

    in.g0_odom_fresh      = H7_RxMeta_IsFresh(&snap.g0_odom_meta, now, H7_TIMEOUT_G0_ODOM_MS) ? 1U : 0U;
    in.v_l_meas           = snap.g0_odom.v_l_meas;
    in.v_r_meas           = snap.g0_odom.v_r_meas;
    in.mot_l_fault        = snap.g0_odom.mot_l_fault;
    in.mot_r_fault        = snap.g0_odom.mot_r_fault;
    in.enc_l_fault        = snap.g0_odom.enc_l_fault;
    in.enc_r_fault        = snap.g0_odom.enc_r_fault;
    in.g0_imu_fault       = snap.g0_odom.imu_fault;
    in.motor_stall        = snap.g0_odom.motor_stall;
    in.g0_imu_fresh       = H7_RxMeta_IsFresh(&snap.g0_imu_meta, now, H7_TIMEOUT_G0_IMU_MS) ? 1U : 0U;
    in.pitch_g0_cdeg      = snap.g0_imu.pitch;

    in.h7_imu_ok          = snap.mems.imu_ok ? 1U : 0U;
    in.pitch_h7_cdeg      = snap.mems.pitch_cdeg;
    in.h7_mag_ok          = snap.mems.mag_ok ? 1U : 0U;
    in.tof_ok             = snap.tof.tof_ok ? 1U : 0U;
    in.tof_front_cm       = snap.tof.tof_front_cm;
    in.tof_cliff          = snap.tof.cliff ? 1U : 0U;
    in.tof_obs_15cm       = snap.tof.obs_15cm ? 1U : 0U;
    in.h7_vbat_low        = snap.health.vbat_low ? 1U : 0U;
    in.h7_vbat_crit       = snap.health.vbat_crit ? 1U : 0U;

    H7_Supervisor_Out_t out;
    H7_Supervisor_Step(&g_sup_ctx, &in, &out);
    g_last_sup_out = out;

    /* Sync emergency task with supervisor state */
    if (out.emit_estop && !g_emerg_active)
    {
      trigger_emergency(out.stop_reason, out.hard_lock);
    }
    else if (!out.emit_estop && g_emerg_active)
    {
      g_rearm_grace_until_ms = now + H7_SUP_REARM_GRACE_MS;
      (void)osThreadFlagsSet(g_t_emergency, H7_FLAG_EMERG_CLEAR);
    }

    /* Queue log records on mode transitions or consensus disagreement */
    if (out.mode_changed || out.consensus_disagree)
    {
      H7_LogRecord_t rec = {
        .tick_ms     = now,
        .event_type  = out.mode_changed ? 1U : 3U,
        .sys_mode    = out.sys_mode,
        .stop_reason = out.stop_reason,
        .fault_mask  = out.fault_mask,
        .v_ref_mms   = out.v_ref,
        .w_ref_mrads = out.w_ref
      };
      (void)H7_Log_Push(&rec);
    }

    /* Transmit 0x109 CAN_H7_CONSENSUS (20 ms) */
    uint8_t buf[CAN_MAX_DLC];
    struct minirover_can_h7_consensus_t cons;
    (void)minirover_can_h7_consensus_init(&cons);
    cons.sys_mode         = out.sys_mode;
    cons.derating_lvl     = out.derating_lvl;
    cons.maneuver_cmd     = out.maneuver_cmd;
    cons.v_prop           = out.v_ref;
    cons.w_prop           = out.w_ref;
    cons.partner_lost     = (out.fault_mask >> 0) & 1U;
    cons.g0_esp_lost      = (out.fault_mask >> 1) & 1U;
    cons.joy_lost         = (out.fault_mask >> 2) & 1U;
    cons.sonar_fault      = (out.fault_mask >> 3) & 1U;
    cons.tof_or_mag_fault = (out.fault_mask >> 4) & 1U;
    cons.thermal_alert    = (out.fault_mask >> 5) & 1U;
    cons.battery_low      = (out.fault_mask >> 6) & 1U;
    cons.critical_fault   = (out.fault_mask >> 7) & 1U;
    cons.seq_cnt          = cons_seq++;
    (void)minirover_can_h7_consensus_pack(buf, &cons, sizeof(buf));
    (void)can_tx_with_crc(MINIROVER_CAN_H7_CONSENSUS_FRAME_ID, MINIROVER_CAN_H7_CONSENSUS_LENGTH, buf);

    /* Transmit 0x209 CAN_H7_ACTUATION_CMD (20 ms, when not overridden by T_H7_Emergency) */
    if (!out.emit_estop)
    {
      struct minirover_can_h7_actuation_cmd_t act;
      (void)minirover_can_h7_actuation_cmd_init(&act);
      act.sys_mode      = out.sys_mode;
      act.derating_lvl  = out.derating_lvl;
      act.maneuver_cmd  = out.maneuver_cmd;
      act.v_ref         = out.v_ref;
      act.w_ref         = out.w_ref;
      act.enable_motors = out.enable_motors;
      act.smooth_brake  = out.smooth_brake;
      act.seq_cnt       = next_act_cmd_seq();
      (void)minirover_can_h7_actuation_cmd_pack(buf, &act, sizeof(buf));
      (void)can_tx_with_crc(MINIROVER_CAN_H7_ACTUATION_CMD_FRAME_ID, MINIROVER_CAN_H7_ACTUATION_CMD_LENGTH, buf);
    }

    RTSA_RecordWcet(H7_TASK_SUPERVISOR, t0);
  }
}

/**
 * @brief Prio 3 (Periodic 50 ms): polls VL53L8CX 8x8 ToF (SPI3) and emits 0x419.
 */
static void StartTask_H7_ToF_Percep(void *argument)
{
  (void)argument;
  uint32_t next_wake = osKernelGetTickCount();
  uint8_t  perc_seq  = 0U;

  for (;;)
  {
    next_wake += H7_TOF_PERIOD_MS;
    (void)osDelayUntil(next_wake);
    uint32_t t0 = RTSA_DwtNow();

    H7_LocalTof_t tof = {
      .tof_left_cm  = 255U,
      .tof_front_cm = 255U,
      .tof_right_cm = 255U,
      .tof_ok       = false,
      .cliff        = false,
      .obs_15cm     = false,
      .updated_tick = osKernelGetTickCount()
    };

#ifdef RTSA_STUB_MODE
    RTSA_BusyWaitUs(WCET_STUB_TOF_US);
    tof.tof_ok = true;
#else
    /* Phase 2 hook: non-blocking vl53l8cx_check_data_ready() over SPI3 */
#endif

    H7_State_SetLocalTof(&tof);

    H7_GlobalState_t snap;
    H7_State_GetSnapshot(&snap);

    uint8_t buf[CAN_MAX_DLC];
    struct minirover_can_h7_perception_t msg;
    (void)minirover_can_h7_perception_init(&msg);
    msg.heading       = snap.mems.heading_cdeg;
    msg.tof_front_cm  = tof.tof_front_cm;
    msg.tof_left_cm   = tof.tof_left_cm;
    msg.tof_right_cm  = tof.tof_right_cm;
    msg.cliff         = tof.cliff ? 1U : 0U;
    msg.tof_ok        = tof.tof_ok ? 1U : 0U;
    msg.mag_ok        = snap.mems.mag_ok ? 1U : 0U;
    msg.obs_15cm      = tof.obs_15cm ? 1U : 0U;
    msg.heading_valid = snap.mems.heading_valid ? 1U : 0U;
    msg.seq_cnt       = perc_seq++;
    (void)minirover_can_h7_perception_pack(buf, &msg, sizeof(buf));
    (void)can_tx_with_crc(MINIROVER_CAN_H7_PERCEPTION_FRAME_ID, MINIROVER_CAN_H7_PERCEPTION_LENGTH, buf);

    RTSA_RecordWcet(H7_TASK_TOF_PERCEP, t0);
  }
}

/**
 * @brief Prio 2 (Periodic 100 ms): VBAT ADC3 hysteresis (1.0 s low / 0.3 s crit),
 *        emits 0x519 CAN_H7_DIAG every 200 ms, and prints 1 Hz VCP summary.
 */
static void StartTask_H7_Health(void *argument)
{
  (void)argument;
  uint32_t next_wake      = osKernelGetTickCount();
  uint32_t cycle_cnt      = 0U;
  uint8_t  diag_seq       = 0U;
  uint32_t low_cnt        = 0U;
  uint32_t crit_cnt       = 0U;
  bool     vbat_low_state = false;
  bool     vbat_crit_state = false;

  for (;;)
  {
    next_wake += H7_HEALTH_PERIOD_MS;
    (void)osDelayUntil(next_wake);
    uint32_t t0 = RTSA_DwtNow();
    cycle_cnt++;

#ifdef RTSA_STUB_MODE
    RTSA_BusyWaitUs(WCET_STUB_HEALTH_US);
#endif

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
      RTSA_RecordWcet(H7_TASK_HEALTH, t0);
      continue;
    }

    /* Sample VBAT (PF5 ADC3) and apply debounce/hysteresis:
     * Ignore 0.0 V readings (USB/ST-Link bench power without battery pack). */
    uint8_t vbat_dv = H7_ADC3_ReadVbatDeciVolt();
    if (vbat_dv >= 20U)
    {
      if (vbat_dv < ROVER_VBAT_LOW_DV)
      {
        if (low_cnt < H7_VBAT_LOW_CYCLES) { low_cnt++; }
        if (low_cnt >= H7_VBAT_LOW_CYCLES) { vbat_low_state = true; }
      }
      else if (vbat_dv > ROVER_VBAT_RECOVER_DV)
      {
        low_cnt        = 0U;
        vbat_low_state = false;
      }

      if (vbat_dv < ROVER_VBAT_CRIT_DV)
      {
        if (crit_cnt < H7_VBAT_CRIT_CYCLES) { crit_cnt++; }
        if (crit_cnt >= H7_VBAT_CRIT_CYCLES)
        {
          vbat_crit_state = true;
          trigger_emergency(MINIROVER_CAN_H7_ESTOP_STOP_REASON_STOP_BATTERY_CRIT_CHOICE, 1U);
        }
      }
      else
      {
        crit_cnt = 0U;
      }
    }
    else
    {
      low_cnt         = 0U;
      crit_cnt        = 0U;
      vbat_low_state  = false;
      vbat_crit_state = false;
    }

    H7_LocalHealth_t health = {
      .vbat_dv      = vbat_dv,
      .vbat_low     = vbat_low_state,
      .vbat_crit    = vbat_crit_state,
      .sd_ok        = true,
      .updated_tick = osKernelGetTickCount()
    };
    H7_State_SetLocalHealth(&health);

    /* Transmit 0x519 CAN_H7_DIAG every 200 ms */
    if ((cycle_cnt % H7_DIAG_TX_DIVIDER) == 0U)
    {
      H7_GlobalState_t snap;
      H7_State_GetSnapshot(&snap);

      uint8_t buf[CAN_MAX_DLC];
      struct minirover_can_h7_diag_t msg;
      (void)minirover_can_h7_diag_init(&msg);
      msg.vbat        = health.vbat_dv;
      msg.vbat_low    = health.vbat_low  ? 1U : 0U;
      msg.vbat_crit   = health.vbat_crit ? 1U : 0U;
      msg.imu_h7_ok   = snap.mems.imu_ok ? 1U : 0U;
      msg.sd_ok       = health.sd_ok     ? 1U : 0U;
      msg.can_err_cnt = snap.can_err_cnt;
      msg.seq_cnt     = diag_seq++;
      (void)minirover_can_h7_diag_pack(buf, &msg, sizeof(buf));
      (void)can_tx_with_crc(MINIROVER_CAN_H7_DIAG_FRAME_ID, MINIROVER_CAN_H7_DIAG_LENGTH, buf);
    }

    /* 1 Hz VCP diagnostic + WCET telemetry line */
    if ((cycle_cnt % H7_VCP_LOG_DIVIDER) == 0U)
    {
      MCP2515_Diag_t diag = {0};
      H7_GlobalState_t snap;
      H7_State_GetSnapshot(&snap);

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
      printf("[H7] MODE=%u DER=%u CMD=%u V=%d W=%d | VBAT=%u.%uV | "
             "TX=%lu(e=%lu) RX=%lu(crc=%lu) EFLG=0x%02X TEC=%u REC=%u | "
             "WCET_max(us): RX=%lu SUP=%lu HLTH=%lu\r\n",
             (unsigned)g_last_sup_out.sys_mode,
             (unsigned)g_last_sup_out.derating_lvl,
             (unsigned)g_last_sup_out.maneuver_cmd,
             (int)g_last_sup_out.v_ref, (int)g_last_sup_out.w_ref,
             (unsigned)(vbat_dv / 10U), (unsigned)(vbat_dv % 10U),
             (unsigned long)g_tx_ok_count, (unsigned long)g_tx_err_count,
             (unsigned long)snap.total_rx_ok, (unsigned long)snap.total_crc_err,
             diag.eflg, diag.tec, diag.rec,
             (unsigned long)g_h7_wcet[H7_TASK_CAN_RX].max_us,
             (unsigned long)g_h7_wcet[H7_TASK_SUPERVISOR].max_us,
             (unsigned long)g_h7_wcet[H7_TASK_HEALTH].max_us);
    }

    RTSA_RecordWcet(H7_TASK_HEALTH, t0);
  }
}

/**
 * @brief Prio 1 (Periodic 200 ms): drains event ring buffer outside critical
 *        sections; auto-suspends cleanly via EventGroup during EMERGENCY (§8).
 */
static void StartTask_H7_SDLog(void *argument)
{
  (void)argument;
  uint32_t next_wake = osKernelGetTickCount();
  H7_LogRecord_t rec;

  for (;;)
  {
    /* Safe-point check: block here without holding any mutex while in EMERGENCY */
    (void)osEventFlagsWait(g_mode_events, H7_EV_LOG_ALLOWED, osFlagsNoClear, osWaitForever);

    next_wake += H7_SDLOG_PERIOD_MS;
    (void)osDelayUntil(next_wake);
    uint32_t t0 = RTSA_DwtNow();

#ifdef RTSA_STUB_MODE
    RTSA_BusyWaitUs(WCET_STUB_SDLOG_US);
#endif

    while (H7_Log_Pop(&rec))
    {
      /* Phase 2 hook: also persist into NOR Flash W25Q128JV ring partition */
      printf("[LOG %lums] ev=%u mode=%u stop=%u fmask=0x%02X v=%d w=%d\r\n",
             (unsigned long)rec.tick_ms, (unsigned)rec.event_type,
             (unsigned)rec.sys_mode, (unsigned)rec.stop_reason,
             (unsigned)rec.fault_mask, (int)rec.v_ref_mms, (int)rec.w_ref_mrads);
    }

    RTSA_RecordWcet(H7_TASK_SDLOG, t0);
  }
}

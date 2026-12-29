/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : app_freertos.c
  * Description        : Code for freertos applications
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "cmsis_os.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include <string.h>
#include "adc.h"
#include "usart.h"
#include "fdcan.h"
#include "tim.h"
#include "rover_protocol.h"
#include "sonar_tdm.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
/**
 * @brief Lock-free-style snapshot of latest validated CAN RX frames for
 *        low-priority UART logging (keeps blocking UART out of T_G4_CAN_Rx).
 */
typedef struct {
  uint8_t                                esp_valid;
  uint8_t                                esp_fresh;
  struct minirover_can_esp32_diag_t      esp_msg;
  uint8_t                                joy_seen;
  uint8_t                                joy_fresh;
  uint32_t                               joy_last_rx_tick;
  struct minirover_can_esp32_joystick_t  joy_msg;
  uint8_t                                odom_seen;
  uint8_t                                odom_fresh;
  uint32_t                               odom_last_rx_tick;
  struct minirover_can_g0_odom_t         odom_msg;
  uint8_t                                diag_valid;
  uint8_t                                diag_fresh;
  struct minirover_can_g4_diag_t         diag_msg;
  uint8_t                                estop_valid;
  struct minirover_can_g4_estop_t        estop_msg;
  uint8_t                                crc_err_seen;
  uint16_t                               last_crc_err_id;
} CanRxLogSnapshot_t;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* Uncomment to compile with timed WCET stubs (RTSA deliverable) */
/* #define RTSA_STUB_MODE */

/*
 * Temporary bench-test drive bridge (M4/M5 integration with STM32G071):
 * translates 0x40B joy_y into straight forward/reverse 0x20A ACTUATION_CMD
 * (w_ref = 0, speed capped at degraded 50% = +/-250 mm/s).
 * Disable once the Stateflow G4_Supervisor task is integrated.
 */
#define G4_BENCH_DRIVE_TEST
#define BENCH_DRIVE_PERIOD_MS (MINIROVER_CAN_G4_ACTUATION_CMD_CYCLE_TIME_MS) /**< 20 ms TX period */
#define BENCH_DRIVE_V_MAX_MMS (250)     /**< Bench cap: 0.25 m/s (50% degraded max, ~7.7 rad/s) */

#define VDDA_APPLI_MV         (3300UL)  /**< Analog reference voltage VDDA [mV] */

/* T_G4_Temp_Health parameters (ICD v3.0 §2 & §8.3) */
#define TEMP_TASK_PERIOD_MS   (MINIROVER_CAN_G4_DIAG_CYCLE_TIME_MS) /**< Exact sampling period [ms] */
#define TEMP_LOG_DIVIDER      (5U)      /**< UART log every 5 cycles = 1000 ms */
#define TEMP_WARN_C           (50)      /**< Warning / derating enter threshold [degC] */
#define TEMP_WARN_HYST_C      (47)      /**< Warning exit hysteresis threshold [degC] */
#define TEMP_CRIT_C           (60)      /**< Critical thermal alarm threshold [degC] */
#define TEMP_CRIT_CYCLES      (15U)     /**< 15 * 200 ms = 3.0 s continuous (Section 4.9) */

/* T_G4_Sonar_TDM parameters (ICD v3.0 §4.1 & §8.3) */
#define SONAR_TASK_PERIOD_MS  (MINIROVER_CAN_G4_SONARS_CYCLE_TIME_MS) /**< Exact TDM slot period [ms] */
#define SONAR_LOG_DIVIDER     (2U)      /**< UART sonar log every 2 * 200 ms = 400 ms */

/* Thread notification flags for T_G4_Emergency (Category B critical faults & BTN1 only) */
#define EMERG_FLAG_THERMAL    (1U << 0) /**< Critical thermal alarm (>= 60 C for 3.0 s) */
#define EMERG_FLAG_BUTTON     (1U << 1) /**< User E-Stop button (BTN1) */
#define EMERG_FLAG_CAN        (1U << 2) /**< Remote CAN_H7_ESTOP (0x009) received */
#define EMERG_FLAG_ALL        (EMERG_FLAG_THERMAL | EMERG_FLAG_BUTTON | EMERG_FLAG_CAN)

#ifdef RTSA_STUB_MODE
#define WCET_STUB_TEMP_US     (500U)    /**< RTSA stub WCET budget for Temp_Health [us] */
#define WCET_STUB_SONAR_US    (300U)    /**< RTSA stub WCET budget for Sonar_TDM [us] */
#endif

#define CAN_RX_FLAG_NEW_MSG   (1U << 0) /**< Set by FDCAN1 RX FIFO0 ISR */
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */
static volatile int32_t g_temp_degC        = 0;  /**< Latest MCU temperature [degC] */
static volatile uint8_t g_thermal_state    = MINIROVER_CAN_G4_DIAG_THERMAL_STATE_THERMAL_OK_CHOICE;
static volatile uint8_t g_can_err_cnt      = 0U; /**< Saturating CAN RX/TX error counter */
static volatile uint8_t g_emergency_active = 0U; /**< 1 while G4 EMERGENCY latch is active */
static CanRxLogSnapshot_t g_can_rx_log     = {0}; /**< Latest CAN RX frames for low-prio logging */
#ifdef G4_BENCH_DRIVE_TEST
static osThreadId_t T_G4_BenchActHandle    = NULL;
static const osThreadAttr_t T_G4_BenchAct_attributes = {
  .name       = "T_G4_BenchAct",
  .priority   = (osPriority_t) osPriorityAboveNormal,
  .stack_size = 256 * 4
};
static struct minirover_can_g4_actuation_cmd_t g_bench_act_tx = {0};
static uint8_t g_bench_act_valid           = 0U;
#endif /* G4_BENCH_DRIVE_TEST */
/* USER CODE END Variables */
/* Definitions for T_G4_CAN_Rx */
osThreadId_t T_G4_CAN_RxHandle;
const osThreadAttr_t T_G4_CAN_Rx_attributes = {
  .name = "T_G4_CAN_Rx",
  .priority = (osPriority_t) osPriorityHigh,
  .stack_size = 256 * 4
};
/* Definitions for T_G4_Temp_Healt */
osThreadId_t T_G4_Temp_HealtHandle;
const osThreadAttr_t T_G4_Temp_Healt_attributes = {
  .name = "T_G4_Temp_Healt",
  .priority = (osPriority_t) osPriorityBelowNormal,
  .stack_size = 256 * 4
};
/* Definitions for T_G4_Emergency */
osThreadId_t T_G4_EmergencyHandle;
const osThreadAttr_t T_G4_Emergency_attributes = {
  .name = "T_G4_Emergency",
  .priority = (osPriority_t) osPriorityRealtime,
  .stack_size = 256 * 4
};
/* Definitions for T_G4_Sonar_TDM */
osThreadId_t T_G4_Sonar_TDMHandle;
const osThreadAttr_t T_G4_Sonar_TDM_attributes = {
  .name = "T_G4_Sonar_TDM",
  .priority = (osPriority_t) osPriorityNormal,
  .stack_size = 256 * 4
};
/* Definitions for uartMutex */
osMutexId_t uartMutexHandle;
const osMutexAttr_t uartMutex_attributes = {
  .name = "uartMutex"
};

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */
static void UART_Log(const char *msg);
#ifdef RTSA_STUB_MODE
static void RTSA_StubBurnUs(uint32_t us);
#endif

static HAL_StatusTypeDef CAN_SendFrame(uint32_t std_id, const uint8_t *data, uint8_t len);
static void CAN_IncErrCnt(void);
static void CAN_SendDiag(int32_t temp_c, uint8_t thermal_state, uint8_t err_cnt, uint8_t seq);
static void CAN_SendSonars(const SonarTdm_Snapshot_t *snap, uint8_t seq);
static void CAN_SendEstop(uint8_t stop_reason, uint8_t hard_lock, uint8_t seq);
#ifdef G4_BENCH_DRIVE_TEST
static void CAN_SendActuationCmd(const struct minirover_can_g4_actuation_cmd_t *cmd);
static void StartTaskBenchAct(void *argument);
#endif /* G4_BENCH_DRIVE_TEST */
static void CAN_HandleRxFrame(const FDCAN_RxHeaderTypeDef *hdr, const uint8_t *data);
static void Sonar_FormatVal(uint16_t dist_cm, uint8_t valid, char *buf, size_t len);
/* USER CODE END FunctionPrototypes */

void StartTaskCanRx(void *argument);
void StartTaskTempHealth(void *argument);
void StartTaskEmergency(void *argument);
void StartTaskSonarTdm(void *argument);

void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/**
  * @brief  FreeRTOS initialization
  * @param  None
  * @retval None
  */
void MX_FREERTOS_Init(void) {
  /* USER CODE BEGIN Init */

  /* USER CODE END Init */
  /* Create the mutex(es) */
  /* creation of uartMutex */
  uartMutexHandle = osMutexNew(&uartMutex_attributes);

  /* USER CODE BEGIN RTOS_MUTEX */
  /* add mutexes, ... */
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* USER CODE BEGIN RTOS_QUEUES */
  /* add queues, ... */
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* creation of T_G4_CAN_Rx */
  T_G4_CAN_RxHandle = osThreadNew(StartTaskCanRx, NULL, &T_G4_CAN_Rx_attributes);

  /* creation of T_G4_Temp_Healt */
  T_G4_Temp_HealtHandle = osThreadNew(StartTaskTempHealth, NULL, &T_G4_Temp_Healt_attributes);

  /* creation of T_G4_Emergency */
  T_G4_EmergencyHandle = osThreadNew(StartTaskEmergency, NULL, &T_G4_Emergency_attributes);

  /* creation of T_G4_Sonar_TDM */
  T_G4_Sonar_TDMHandle = osThreadNew(StartTaskSonarTdm, NULL, &T_G4_Sonar_TDM_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
#ifdef G4_BENCH_DRIVE_TEST
  T_G4_BenchActHandle = osThreadNew(StartTaskBenchAct, NULL, &T_G4_BenchAct_attributes);
#endif /* G4_BENCH_DRIVE_TEST */
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */

}

/* USER CODE BEGIN Header_StartTaskCanRx */
/**
  * @brief  Function implementing the T_G4_CAN_Rx thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartTaskCanRx */
void StartTaskCanRx(void *argument)
{
  /* USER CODE BEGIN StartTaskCanRx */
  (void)argument;

  FDCAN_RxHeaderTypeDef rx_hdr;
  uint8_t rx_data[CAN_MAX_DLC];

  /* Infinite loop: sleep at 0% CPU until RX ISR sets the thread flag */
  for(;;)
  {
    uint32_t flags = osThreadFlagsWait(CAN_RX_FLAG_NEW_MSG, osFlagsWaitAny, osWaitForever);
    if ((flags & osFlagsError) == 0U)
    {
      /* Drain all pending frames from RX FIFO 0 */
      while (HAL_FDCAN_GetRxFifoFillLevel(&hfdcan1, FDCAN_RX_FIFO0) > 0U)
      {
        if (HAL_FDCAN_GetRxMessage(&hfdcan1, FDCAN_RX_FIFO0, &rx_hdr, rx_data) == HAL_OK)
        {
          CAN_HandleRxFrame(&rx_hdr, rx_data);
        }
      }
    }
  }
  /* USER CODE END StartTaskCanRx */
}

/* USER CODE BEGIN Header_StartTaskTempHealth */
/**
* @brief Function implementing the T_G4_Temp_Healt thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartTaskTempHealth */
void StartTaskTempHealth(void *argument)
{
  /* USER CODE BEGIN StartTaskTempHealth */
  (void)argument;

  uint32_t next_tick     = osKernelGetTickCount();
  uint32_t crit_cnt      = 0U;
  uint32_t log_div       = 0U;
  uint32_t sonar_log_div = 0U;
  uint8_t  alarm_sent    = 0U;
  uint8_t  seq_cnt       = 0U;

  char     line[120];

  /* Infinite loop: exact 200 ms period without drift */
  for(;;)
  {
#ifdef RTSA_STUB_MODE
    /* RTSA deliverable: consume CPU time matching estimated WCET */
    RTSA_StubBurnUs(WCET_STUB_TEMP_US);
#else
    HAL_ADC_Start(&hadc1);
    if (HAL_ADC_PollForConversion(&hadc1, 20U) == HAL_OK)
    {
      uint32_t adc_raw = HAL_ADC_GetValue(&hadc1);
      int32_t  temp_c  = __LL_ADC_CALC_TEMPERATURE(VDDA_APPLI_MV, adc_raw, LL_ADC_RESOLUTION_12B);
      g_temp_degC      = temp_c;

      /* Evaluate thermal thresholds with hysteresis (ICD v3.0 §2 & Section 4.9) */
      if (temp_c >= TEMP_CRIT_C)
      {
        if (crit_cnt < TEMP_CRIT_CYCLES)
        {
          crit_cnt++;
        }
        if (crit_cnt >= TEMP_CRIT_CYCLES)
        {
          g_thermal_state = MINIROVER_CAN_G4_DIAG_THERMAL_STATE_THERMAL_CRIT_CHOICE;
          if (!alarm_sent)
          {
            alarm_sent = 1U;
            /* Preempt immediately into T_G4_Emergency */
            (void)osThreadFlagsSet(T_G4_EmergencyHandle, EMERG_FLAG_THERMAL);
          }
        }
        else
        {
          g_thermal_state = MINIROVER_CAN_G4_DIAG_THERMAL_STATE_THERMAL_WARN_CHOICE;
        }
      }
      else if (temp_c >= TEMP_WARN_C)
      {
        crit_cnt        = 0U;
        alarm_sent      = 0U;
        g_thermal_state = MINIROVER_CAN_G4_DIAG_THERMAL_STATE_THERMAL_WARN_CHOICE;
      }
      else if (temp_c < TEMP_WARN_HYST_C)
      {
        crit_cnt        = 0U;
        alarm_sent      = 0U;
        g_thermal_state = MINIROVER_CAN_G4_DIAG_THERMAL_STATE_THERMAL_OK_CHOICE;
      }
      else
      {
        /* Hysteresis band [47..49 degC]: reset critical timer, keep WARN if active */
        crit_cnt   = 0U;
        alarm_sent = 0U;
      }

      CAN_SendDiag(temp_c, g_thermal_state, g_can_err_cnt, seq_cnt++);

      /* Snapshot CAN RX diagnostic log state atomically (zero blocking in T_G4_CAN_Rx) */
      CanRxLogSnapshot_t rx_log;
      taskENTER_CRITICAL();
      rx_log = g_can_rx_log;
      g_can_rx_log.estop_valid  = 0U;
      g_can_rx_log.crc_err_seen = 0U;
      taskEXIT_CRITICAL();

      if (rx_log.crc_err_seen != 0U)
      {
        snprintf(line, sizeof(line),
                 "[CAN_RX] ID=0x%03X | CRC=ERR (discarded)\r\n",
                 (unsigned int)rx_log.last_crc_err_id);
        UART_Log(line);
      }
      if (rx_log.estop_valid != 0U)
      {
        snprintf(line, sizeof(line),
                 "[CAN_RX] ID=0x%03X (ESTOP) | seq=%3u | reason=%u | lock=%u | CRC=OK\r\n",
                 (unsigned int)MINIROVER_CAN_G4_ESTOP_FRAME_ID,
                 (unsigned int)rx_log.estop_msg.seq_cnt,
                 (unsigned int)rx_log.estop_msg.stop_reason,
                 (unsigned int)rx_log.estop_msg.hard_lock);
        UART_Log(line);
      }

      /* Log temperature & CAN RX summaries over UART every 1 second (5 cycles * 200 ms) */
      log_div++;
      if (log_div >= TEMP_LOG_DIVIDER)
      {
        log_div = 0U;
        taskENTER_CRITICAL();
        g_can_rx_log.esp_valid  = 0U;
        g_can_rx_log.diag_valid = 0U;
        taskEXIT_CRITICAL();

        const char *st_str = (g_thermal_state == MINIROVER_CAN_G4_DIAG_THERMAL_STATE_THERMAL_CRIT_CHOICE) ? "CRIT" :
                             (g_thermal_state == MINIROVER_CAN_G4_DIAG_THERMAL_STATE_THERMAL_WARN_CHOICE) ? "WARN" : "OK";
        snprintf(line, sizeof(line),
                 "[TEMP] raw=%4lu | T=%ld C | state=%s | can_err=%u\r\n",
                 (unsigned long)adc_raw, (long)temp_c, st_str, (unsigned int)g_can_err_cnt);
        UART_Log(line);
        HAL_GPIO_TogglePin(LD2_GPIO_Port, LD2_Pin);

        if (rx_log.esp_valid != 0U)
        {
          snprintf(line, sizeof(line),
                   "[CAN_RX] ID=0x513 (ESP32) | seq=%3u (%s) | master=%u | g0=%u | uart=%u | bt=%u | err=%u/%u | CRC=OK\r\n",
                   (unsigned int)rx_log.esp_msg.seq_cnt,
                   (rx_log.esp_fresh != 0U) ? "OK" : "STALE",
                   (unsigned int)rx_log.esp_msg.active_master_node,
                   (unsigned int)rx_log.esp_msg.g0_alive,
                   (unsigned int)rx_log.esp_msg.uart_link_ok,
                   (unsigned int)rx_log.esp_msg.bt_joy_connected,
                   (unsigned int)rx_log.esp_msg.can_err_cnt,
                   (unsigned int)rx_log.esp_msg.uart_err_cnt);
          UART_Log(line);
        }

        if (rx_log.diag_valid != 0U)
        {
          snprintf(line, sizeof(line),
                   "[CAN_RX] ID=0x50A | seq=%3u (%s) | T=%d C | state=%u | CRC=OK\r\n",
                   (unsigned int)rx_log.diag_msg.seq_cnt,
                   (rx_log.diag_fresh != 0U) ? "OK" : "STALE",
                   (int)(rx_log.diag_msg.temp_g4 / CAN_TEMP_SCALE_CC),
                   (unsigned int)rx_log.diag_msg.thermal_state);
          UART_Log(line);
        }
      }

      /* Log latest TDM sonar snapshot every 400 ms (keeps blocking UART out of 30 ms sonar task) */
      sonar_log_div++;
      if (sonar_log_div >= SONAR_LOG_DIVIDER)
      {
        sonar_log_div = 0U;
        SonarTdm_Snapshot_t s_snap;
        SonarTdm_GetSnapshot(&s_snap);

        char s_l[8], s_f[8], s_r[8];
        Sonar_FormatVal(s_snap.dist_cm[SONAR_ID_LEFT],  s_snap.valid[SONAR_ID_LEFT],  s_l, sizeof(s_l));
        Sonar_FormatVal(s_snap.dist_cm[SONAR_ID_FRONT], s_snap.valid[SONAR_ID_FRONT], s_f, sizeof(s_f));
        Sonar_FormatVal(s_snap.dist_cm[SONAR_ID_RIGHT], s_snap.valid[SONAR_ID_RIGHT], s_r, sizeof(s_r));

        static const char k_id_ch[3] = { 'L', 'F', 'R' };
        char last_ch = (s_snap.last_id < SONAR_TDM_COUNT) ? k_id_ch[s_snap.last_id] : '?';
        const char *mov_str = (s_snap.mov_dir == SONAR_MOV_EVADE_LEFT)  ? "EV_L" :
                              (s_snap.mov_dir == SONAR_MOV_EVADE_RIGHT) ? "EV_R" : "NONE";

        snprintf(line, sizeof(line),
                 "[SONAR] L=%s | F=%s | R=%s | v=%u%u%u | last=%c | mov=%s\r\n",
                 s_l, s_f, s_r,
                 (unsigned int)s_snap.valid[SONAR_ID_LEFT],
                 (unsigned int)s_snap.valid[SONAR_ID_FRONT],
                 (unsigned int)s_snap.valid[SONAR_ID_RIGHT],
                 last_ch, mov_str);
        UART_Log(line);

        if (rx_log.joy_seen != 0U)
        {
          uint32_t age_ms = osKernelGetTickCount() - rx_log.joy_last_rx_tick;
          if (age_ms > ROVER_HB_TIMEOUT_MS)
          {
            snprintf(line, sizeof(line),
                     "[CAN_RX] ID=0x40B (JOY) | TIMEOUT (%lu ms > %u ms) | joy_lost=1\r\n",
                     (unsigned long)age_ms, (unsigned int)ROVER_HB_TIMEOUT_MS);
          }
          else
          {
            snprintf(line, sizeof(line),
                     "[CAN_RX] ID=0x40B (JOY) | seq=%3u (%s) | X=%5d Y=%5d | B=%u S=%u | v=%u | CRC=OK\r\n",
                     (unsigned int)rx_log.joy_msg.seq_cnt,
                     (rx_log.joy_fresh != 0U) ? "OK" : "STALE",
                     (int)rx_log.joy_msg.joy_x,
                     (int)rx_log.joy_msg.joy_y,
                     (unsigned int)rx_log.joy_msg.btn_estop,
                     (unsigned int)rx_log.joy_msg.btn_rearm,
                     (unsigned int)rx_log.joy_msg.joy_valid);
          }
          UART_Log(line);
        }

#ifdef G4_BENCH_DRIVE_TEST
        struct minirover_can_g4_actuation_cmd_t act_snap;
        uint8_t act_valid = 0U;
        taskENTER_CRITICAL();
        act_valid = g_bench_act_valid;
        act_snap  = g_bench_act_tx;
        taskEXIT_CRITICAL();
        if (act_valid != 0U)
        {
          snprintf(line, sizeof(line),
                   "[CAN_TX] ID=0x20A (ACT) | seq=%3u | mode=%u | v=%4d mm/s | w=%4d | en=%u | brk=%u\r\n",
                   (unsigned int)act_snap.seq_cnt,
                   (unsigned int)act_snap.sys_mode,
                   (int)act_snap.v_ref,
                   (int)act_snap.w_ref,
                   (unsigned int)act_snap.enable_motors,
                   (unsigned int)act_snap.smooth_brake);
          UART_Log(line);
        }
#endif /* G4_BENCH_DRIVE_TEST */

        if (rx_log.odom_seen != 0U)
        {
          uint32_t odom_age_ms = osKernelGetTickCount() - rx_log.odom_last_rx_tick;
          if (odom_age_ms > ROVER_HB_TIMEOUT_MS)
          {
            snprintf(line, sizeof(line),
                     "[CAN_RX] ID=0x30C (G0_ODOM) | TIMEOUT (%lu ms > %u ms)\r\n",
                     (unsigned long)odom_age_ms, (unsigned int)ROVER_HB_TIMEOUT_MS);
          }
          else
          {
            snprintf(line, sizeof(line),
                     "[CAN_RX] ID=0x30C (G0_ODOM) | seq=%3u (%s) | vL=%4d vR=%4d mm/s | pwm=%3u%% | en=%u | CRC=OK\r\n",
                     (unsigned int)rx_log.odom_msg.seq_cnt,
                     (rx_log.odom_fresh != 0U) ? "OK" : "STALE",
                     (int)rx_log.odom_msg.v_l_meas,
                     (int)rx_log.odom_msg.v_r_meas,
                     (unsigned int)rx_log.odom_msg.pwm_avg_pct,
                     (unsigned int)rx_log.odom_msg.motors_enabled);
          }
          UART_Log(line);
        }
      }
    }
    HAL_ADC_Stop(&hadc1);
#endif /* RTSA_STUB_MODE */

    next_tick += TEMP_TASK_PERIOD_MS;
    osDelayUntil(next_tick);
  }
  /* USER CODE END StartTaskTempHealth */
}

/* USER CODE BEGIN Header_StartTaskEmergency */
/**
* @brief Function implementing the T_G4_Emergency thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartTaskEmergency */
void StartTaskEmergency(void *argument)
{
  /* USER CODE BEGIN StartTaskEmergency */
  (void)argument;
  uint8_t estop_seq = 0U;
  char    line[96];

  /* Infinite loop: sleep at 0% CPU until a critical emergency event arrives */
  for(;;)
  {
    uint32_t flags = osThreadFlagsWait(EMERG_FLAG_ALL, osFlagsWaitAny, osWaitForever);
    if ((flags & osFlagsError) == 0U)
    {
      /* Map trigger flag to ICD v3.0 StopReason_t */
      uint8_t reason = MINIROVER_CAN_G4_ESTOP_STOP_REASON_STOP_NONE_CHOICE;
      if ((flags & EMERG_FLAG_BUTTON) != 0U)
      {
        reason = MINIROVER_CAN_G4_ESTOP_STOP_REASON_STOP_USER_BUTTON_CHOICE;
      }
      else if ((flags & EMERG_FLAG_THERMAL) != 0U)
      {
        reason = MINIROVER_CAN_G4_ESTOP_STOP_REASON_STOP_THERMAL_CRIT_CHOICE;
      }
      else if ((flags & EMERG_FLAG_CAN) != 0U)
      {
        reason = MINIROVER_CAN_G4_ESTOP_STOP_REASON_STOP_COMM_LOST_CHOICE;
      }

      g_emergency_active = 1U;
      HAL_GPIO_WritePin(LD2_GPIO_Port, LD2_Pin, GPIO_PIN_SET);

      /* Transmit CAN_G4_ESTOP (0x00A) immediately on onset */
      CAN_SendEstop(reason, 0U, estop_seq++);

      snprintf(line, sizeof(line),
               "\r\n!!! [EMERGENCY] CAN_G4_ESTOP (0x00A) | reason=%u | T=%ld C !!!\r\n",
               (unsigned int)reason, (long)g_temp_degC);
      UART_Log(line);

      /* Repeat CAN_G4_ESTOP every 20 ms while EMERGENCY remains latched (ICD v5.0 §4.2) */
      uint32_t next_tick = osKernelGetTickCount();
      while (g_emergency_active != 0U)
      {
        next_tick += MINIROVER_CAN_G4_ESTOP_CYCLE_TIME_MS;
        osDelayUntil(next_tick);
        if (g_emergency_active != 0U)
        {
          CAN_SendEstop(reason, 0U, estop_seq++);
        }
      }

      HAL_GPIO_WritePin(LD2_GPIO_Port, LD2_Pin, GPIO_PIN_RESET);
      UART_Log("=== [EMERGENCY CLEARED] Rearmed via BTN2 (Start) ===\r\n");
    }
  }
  /* USER CODE END StartTaskEmergency */
}

/* USER CODE BEGIN Header_StartTaskSonarTdm */
/**
* @brief Function implementing the T_G4_Sonar_TDM thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartTaskSonarTdm */
void StartTaskSonarTdm(void *argument)
{
  /* USER CODE BEGIN StartTaskSonarTdm */
  (void)argument;

#ifndef RTSA_STUB_MODE
  SonarTdm_Init(&htim1, osThreadGetId());
  uint8_t             seq_cnt = 0U;
  SonarTdm_Snapshot_t snap;
#endif /* RTSA_STUB_MODE */

  uint32_t next_tick = osKernelGetTickCount();

  /* Infinite loop: exact 30 ms TDM cycle (L -> F -> R, 90 ms full scan) */
  for(;;)
  {
#ifdef RTSA_STUB_MODE
    /* RTSA deliverable: consume CPU time matching estimated WCET */
    RTSA_StubBurnUs(WCET_STUB_SONAR_US);
#else
    SonarTdm_Step(&snap);
    /* Publish 0x412 only after the initial L->F->R boot sweep avoids false FAULTs */
    if (snap.ready != 0U)
    {
      CAN_SendSonars(&snap, seq_cnt++);
    }
#endif /* RTSA_STUB_MODE */

    next_tick += SONAR_TASK_PERIOD_MS;
    if (osDelayUntil(next_tick) != osOK)
    {
      /* Overrun recovery: enforce >= 5 ms acoustic quiet guard and re-sync phase */
      (void)osDelay(5U);
      next_tick = osKernelGetTickCount();
    }
  }
  /* USER CODE END StartTaskSonarTdm */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */
/**
 * @brief  Transmit a null-terminated log string over LPUART1 protected by uartMutex.
 * @param  msg Null-terminated string to transmit.
 */
static void UART_Log(const char *msg)
{
  if (msg == NULL)
  {
    return;
  }

  if (osMutexAcquire(uartMutexHandle, osWaitForever) == osOK)
  {
    HAL_UART_Transmit(&hlpuart1, (uint8_t *)msg, (uint16_t)strlen(msg), HAL_MAX_DELAY);
    (void)osMutexRelease(uartMutexHandle);
  }
}

#ifdef RTSA_STUB_MODE
/**
 * @brief  Calibrated DWT->CYCCNT busy-wait loop to simulate task WCET in RTSA mode.
 * @param  us Number of microseconds to burn on the CPU.
 */
static void RTSA_StubBurnUs(uint32_t us)
{
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->CTRL        |= DWT_CTRL_CYCCNTENA_Msk;

  uint32_t start  = DWT->CYCCNT;
  uint32_t cycles = us * (SystemCoreClock / 1000000UL);
  while ((DWT->CYCCNT - start) < cycles)
  {
    __NOP();
  }
}
#endif

/**
 * @brief  Send a Classic CAN 2.0A frame (standard 11-bit ID, 0..8 bytes).
 * @param  std_id Standard 11-bit CAN identifier (CAN_STD_ID_MIN..CAN_STD_ID_MAX).
 * @param  data   Pointer to payload bytes.
 * @param  len    Payload length in bytes (0..CAN_MAX_DLC).
 * @retval HAL status.
 */
static HAL_StatusTypeDef CAN_SendFrame(uint32_t std_id, const uint8_t *data, uint8_t len)
{
  static const uint32_t dlc_lut[CAN_MAX_DLC + 1U] = {
    FDCAN_DLC_BYTES_0, FDCAN_DLC_BYTES_1, FDCAN_DLC_BYTES_2,
    FDCAN_DLC_BYTES_3, FDCAN_DLC_BYTES_4, FDCAN_DLC_BYTES_5,
    FDCAN_DLC_BYTES_6, FDCAN_DLC_BYTES_7, FDCAN_DLC_BYTES_8
  };

  if ((data == NULL) || (len > CAN_MAX_DLC))
  {
    return HAL_ERROR;
  }

  FDCAN_TxHeaderTypeDef tx_hdr = {0};
  tx_hdr.Identifier          = std_id;
  tx_hdr.IdType              = FDCAN_STANDARD_ID;
  tx_hdr.TxFrameType         = FDCAN_DATA_FRAME;
  tx_hdr.DataLength          = dlc_lut[len];
  tx_hdr.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
  tx_hdr.BitRateSwitch       = FDCAN_BRS_OFF;
  tx_hdr.FDFormat            = FDCAN_CLASSIC_CAN;
  tx_hdr.TxEventFifoControl  = FDCAN_NO_TX_EVENTS;
  tx_hdr.MessageMarker       = 0U;

  /* Guard FDCAN1 Tx FIFO Message RAM access across concurrent RTOS tasks */
  taskENTER_CRITICAL();
  HAL_StatusTypeDef status = HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &tx_hdr, data);
  taskEXIT_CRITICAL();

  if (status != HAL_OK)
  {
    CAN_IncErrCnt();
  }

  return status;
}

/**
 * @brief  Atomically increment the saturating CAN RX/TX error counter (0..255).
 */
static void CAN_IncErrCnt(void)
{
  taskENTER_CRITICAL();
  if (g_can_err_cnt < 255U)
  {
    g_can_err_cnt++;
  }
  taskEXIT_CRITICAL();
}

/**
 * @brief  Pack and transmit CAN_G4_DIAG (0x50A, 6 bytes) using cantools and ICD v3.0 CRC-8.
 * @param  temp_c        Internal MCU temperature in degrees Celsius.
 * @param  thermal_state Thermal status choice (MINIROVER_CAN_G4_DIAG_THERMAL_STATE_*).
 * @param  err_cnt       Saturating CAN error counter.
 * @param  seq           Cyclic sequence counter (0..255).
 */
static void CAN_SendDiag(int32_t temp_c, uint8_t thermal_state, uint8_t err_cnt, uint8_t seq)
{
  struct minirover_can_g4_diag_t msg = {0};
  uint8_t tx_data[MINIROVER_CAN_G4_DIAG_LENGTH];

  msg.temp_g4       = (int16_t)(temp_c * CAN_TEMP_SCALE_CC);
  msg.thermal_state = thermal_state;
  msg.can_err_cnt   = err_cnt;
  msg.seq_cnt       = seq;
  msg.crc8          = 0U;

  if (minirover_can_g4_diag_pack(tx_data, &msg, sizeof(tx_data)) == (int)MINIROVER_CAN_G4_DIAG_LENGTH)
  {
    /* Compute end-to-end CRC-8 over [id_lo, id_hi, B0..B4] */
    tx_data[MINIROVER_CAN_G4_DIAG_LENGTH - 1U] = rover_crc8_can_compute(
      (uint16_t)MINIROVER_CAN_G4_DIAG_FRAME_ID,
      tx_data,
      MINIROVER_CAN_G4_DIAG_LENGTH - 1U
    );
    (void)CAN_SendFrame(MINIROVER_CAN_G4_DIAG_FRAME_ID, tx_data, MINIROVER_CAN_G4_DIAG_LENGTH);
  }
}

/**
 * @brief  Pack and transmit CAN_G4_SONARS (0x412, 8 bytes) using cantools and ICD v3.0 CRC-8.
 * @param  snap Pointer to latest TDM sonar snapshot.
 * @param  seq  Cyclic sequence counter (0..255).
 */
static void CAN_SendSonars(const SonarTdm_Snapshot_t *snap, uint8_t seq)
{
  if (snap == NULL)
  {
    return;
  }

  struct minirover_can_g4_sonars_t msg = {0};
  uint8_t tx_data[MINIROVER_CAN_G4_SONARS_LENGTH];

  msg.sonar_front_cm    = snap->dist_cm[SONAR_ID_FRONT];
  msg.sonar_left_cm     = snap->dist_cm[SONAR_ID_LEFT];
  msg.sonar_right_cm    = snap->dist_cm[SONAR_ID_RIGHT];
  msg.sonar_left_valid  = snap->valid[SONAR_ID_LEFT];
  msg.sonar_front_valid = snap->valid[SONAR_ID_FRONT];
  msg.sonar_right_valid = snap->valid[SONAR_ID_RIGHT];
  msg.sonar_last_id     = snap->last_id;
  msg.seq_cnt           = seq;
  msg.crc8              = 0U;

  if (minirover_can_g4_sonars_pack(tx_data, &msg, sizeof(tx_data)) == (int)MINIROVER_CAN_G4_SONARS_LENGTH)
  {
    /* Compute end-to-end CRC-8 over [id_lo, id_hi, B0..B6] */
    tx_data[MINIROVER_CAN_G4_SONARS_LENGTH - 1U] = rover_crc8_can_compute(
      (uint16_t)MINIROVER_CAN_G4_SONARS_FRAME_ID,
      tx_data,
      MINIROVER_CAN_G4_SONARS_LENGTH - 1U
    );
    (void)CAN_SendFrame(MINIROVER_CAN_G4_SONARS_FRAME_ID, tx_data, MINIROVER_CAN_G4_SONARS_LENGTH);
  }
}

/**
 * @brief  Format a single sonar reading for compact UART console output.
 * @param  dist_cm Measured distance [cm] or special code (4094/4095).
 * @param  valid   Validity flag (0=FAULT, 1=OK/NO_ECHO).
 * @param  buf     Destination string buffer.
 * @param  len     Destination buffer capacity in bytes.
 */
static void Sonar_FormatVal(uint16_t dist_cm, uint8_t valid, char *buf, size_t len)
{
  if ((valid == 0U) || (dist_cm == MINIROVER_CAN_G4_SONARS_SONAR_FRONT_CM_SENSOR_FAULT_CHOICE))
  {
    snprintf(buf, len, "FAULT");
  }
  else if (dist_cm == MINIROVER_CAN_G4_SONARS_SONAR_FRONT_CM_NO_ECHO_CHOICE)
  {
    snprintf(buf, len, "NO_EC");
  }
  else
  {
    snprintf(buf, len, "%3ucm", (unsigned int)dist_cm);
  }
}

/**
 * @brief  Pack and transmit CAN_G4_ESTOP (0x00A, 4 bytes) using cantools and ICD v3.0 CRC-8.
 * @param  stop_reason StopReason_t choice (MINIROVER_CAN_G4_ESTOP_STOP_REASON_*).
 * @param  hard_lock   1 if power-cycle required, 0 if rearmable via BTN2.
 * @param  seq         Cyclic sequence counter (0..255).
 */
static void CAN_SendEstop(uint8_t stop_reason, uint8_t hard_lock, uint8_t seq)
{
  struct minirover_can_g4_estop_t msg = {0};
  uint8_t tx_data[MINIROVER_CAN_G4_ESTOP_LENGTH];

  msg.stop_reason = stop_reason;
  msg.hard_lock   = (hard_lock != 0U) ? 1U : 0U;
  msg.seq_cnt     = seq;
  msg.crc8        = 0U;

  if (minirover_can_g4_estop_pack(tx_data, &msg, sizeof(tx_data)) == (int)MINIROVER_CAN_G4_ESTOP_LENGTH)
  {
    /* Compute end-to-end CRC-8 over [id_lo, id_hi, B0..B2] */
    tx_data[MINIROVER_CAN_G4_ESTOP_LENGTH - 1U] = rover_crc8_can_compute(
      (uint16_t)MINIROVER_CAN_G4_ESTOP_FRAME_ID,
      tx_data,
      MINIROVER_CAN_G4_ESTOP_LENGTH - 1U
    );
    (void)CAN_SendFrame(MINIROVER_CAN_G4_ESTOP_FRAME_ID, tx_data, MINIROVER_CAN_G4_ESTOP_LENGTH);
  }
}

#ifdef G4_BENCH_DRIVE_TEST
/**
 * @brief  Pack and transmit CAN_G4_ACTUATION_CMD (0x20A, 8 bytes) with ICD v5.0 CRC-8.
 * @param  cmd Pointer to populated actuation command structure (crc8 field ignored).
 */
static void CAN_SendActuationCmd(const struct minirover_can_g4_actuation_cmd_t *cmd)
{
  if (cmd == NULL)
  {
    return;
  }

  uint8_t tx_data[MINIROVER_CAN_G4_ACTUATION_CMD_LENGTH];
  if (minirover_can_g4_actuation_cmd_pack(tx_data, cmd, sizeof(tx_data)) ==
      (int)MINIROVER_CAN_G4_ACTUATION_CMD_LENGTH)
  {
    tx_data[MINIROVER_CAN_G4_ACTUATION_CMD_LENGTH - 1U] = rover_crc8_can_compute(
      (uint16_t)MINIROVER_CAN_G4_ACTUATION_CMD_FRAME_ID,
      tx_data,
      MINIROVER_CAN_G4_ACTUATION_CMD_LENGTH - 1U
    );
    (void)CAN_SendFrame(MINIROVER_CAN_G4_ACTUATION_CMD_FRAME_ID, tx_data,
                        MINIROVER_CAN_G4_ACTUATION_CMD_LENGTH);
  }
}

/**
 * @brief  Temporary 20 ms bench-test task: maps 0x40B joy_y to straight
 *         forward/reverse 0x20A CAN_G4_ACTUATION_CMD (w_ref = 0) for G0 PID testing.
 */
static void StartTaskBenchAct(void *argument)
{
  (void)argument;

  uint32_t next_tick = osKernelGetTickCount();
  uint8_t  act_seq   = 0U;

  for (;;)
  {
    uint32_t now_tick = osKernelGetTickCount();
    CanRxLogSnapshot_t rx_snap;
    taskENTER_CRITICAL();
    rx_snap = g_can_rx_log;
    taskEXIT_CRITICAL();

    const bool joy_ok =
      (rx_snap.joy_seen != 0U) &&
      (rx_snap.joy_msg.joy_valid != 0U) &&
      ((now_tick - rx_snap.joy_last_rx_tick) <= ROVER_HB_TIMEOUT_MS);

    struct minirover_can_g4_actuation_cmd_t cmd = {0};
    cmd.seq_cnt = act_seq++;

    if (g_emergency_active != 0U)
    {
      /* EMERGENCY latched: keep motors disabled with zero setpoint */
      cmd.sys_mode      = MINIROVER_CAN_G4_ACTUATION_CMD_SYS_MODE_SYS_MODE_EMERGENCY_CHOICE;
      cmd.derating_lvl  = MINIROVER_CAN_G4_ACTUATION_CMD_DERATING_LVL_DERATING_STOP_CHOICE;
      cmd.maneuver_cmd  = MINIROVER_CAN_G4_ACTUATION_CMD_MANEUVER_CMD_CMD_STOP_CHOICE;
      cmd.v_ref         = 0;
      cmd.w_ref         = 0;
      cmd.enable_motors = 0U;
      cmd.smooth_brake  = 0U;
    }
    else if (!joy_ok)
    {
      /* Controller absent or timed out (> 60 ms): fail-safe zero command */
      cmd.sys_mode      = MINIROVER_CAN_G4_ACTUATION_CMD_SYS_MODE_SYS_MODE_DEGRADED_CHOICE;
      cmd.derating_lvl  = MINIROVER_CAN_G4_ACTUATION_CMD_DERATING_LVL_DERATING_50_PCT_CHOICE;
      cmd.maneuver_cmd  = MINIROVER_CAN_G4_ACTUATION_CMD_MANEUVER_CMD_CMD_BRAKE_SMOOTH_CHOICE;
      cmd.v_ref         = 0;
      cmd.w_ref         = 0;
      cmd.enable_motors = 0U;
      cmd.smooth_brake  = 1U;
    }
    else
    {
      /* Straight forward/reverse test only: map joy_y [-1000..+1000] -> [-250..+250] mm/s */
      int32_t v_mms = ((int32_t)rx_snap.joy_msg.joy_y * (int32_t)BENCH_DRIVE_V_MAX_MMS) / 1000;
      if (v_mms > BENCH_DRIVE_V_MAX_MMS)
      {
        v_mms = BENCH_DRIVE_V_MAX_MMS;
      }
      else if (v_mms < -BENCH_DRIVE_V_MAX_MMS)
      {
        v_mms = -BENCH_DRIVE_V_MAX_MMS;
      }

      cmd.sys_mode      = MINIROVER_CAN_G4_ACTUATION_CMD_SYS_MODE_SYS_MODE_DEGRADED_CHOICE;
      cmd.derating_lvl  = MINIROVER_CAN_G4_ACTUATION_CMD_DERATING_LVL_DERATING_50_PCT_CHOICE;
      cmd.maneuver_cmd  = (v_mms != 0)
                            ? MINIROVER_CAN_G4_ACTUATION_CMD_MANEUVER_CMD_CMD_DRIVE_MANUAL_CHOICE
                            : MINIROVER_CAN_G4_ACTUATION_CMD_MANEUVER_CMD_CMD_STOP_CHOICE;
      cmd.v_ref         = (int16_t)v_mms;
      cmd.w_ref         = 0;
      cmd.enable_motors = 1U;
      cmd.smooth_brake  = 0U;
    }

    CAN_SendActuationCmd(&cmd);

    taskENTER_CRITICAL();
    g_bench_act_tx    = cmd;
    g_bench_act_valid = 1U;
    taskEXIT_CRITICAL();

    next_tick += BENCH_DRIVE_PERIOD_MS;
    if (osDelayUntil(next_tick) != osOK)
    {
      next_tick = osKernelGetTickCount();
    }
  }
}
#endif /* G4_BENCH_DRIVE_TEST */

/**
 * @brief  Validate ICD v3.0 CRC-8 and sequence freshness, then decode incoming CAN frames.
 * @param  hdr  Pointer to received FDCAN header.
 * @param  data Pointer to received payload buffer (up to CAN_MAX_DLC bytes).
 */
static void CAN_HandleRxFrame(const FDCAN_RxHeaderTypeDef *hdr, const uint8_t *data)
{
  static uint8_t  diag_seq_init    = 0U;
  static uint8_t  diag_prev_seq    = 0U;
  static uint8_t  esp_seq_init     = 0U;
  static uint8_t  esp_prev_seq     = 0U;
  static uint8_t  joy_seq_init     = 0U;
  static uint8_t  joy_prev_seq     = 0U;
  static uint32_t joy_last_tick    = 0U;
  static uint8_t  joy_prev_rearm   = 0U;
  static uint8_t  odom_seq_init    = 0U;
  static uint8_t  odom_prev_seq    = 0U;
  static uint32_t odom_last_tick   = 0U;

  if (hdr->Identifier == MINIROVER_CAN_G4_DIAG_FRAME_ID)
  {
    uint8_t expected_crc = rover_crc8_can_compute(
      (uint16_t)hdr->Identifier,
      data,
      MINIROVER_CAN_G4_DIAG_LENGTH - 1U
    );

    if (expected_crc != data[MINIROVER_CAN_G4_DIAG_LENGTH - 1U])
    {
      /* Bad CRC: discard frame without updating prev_seq or last_rx_tick */
      CAN_IncErrCnt();
      taskENTER_CRITICAL();
      g_can_rx_log.crc_err_seen    = 1U;
      g_can_rx_log.last_crc_err_id = (uint16_t)hdr->Identifier;
      taskEXIT_CRITICAL();
      return;
    }

    struct minirover_can_g4_diag_t rx_msg;
    if (minirover_can_g4_diag_unpack(&rx_msg, data, MINIROVER_CAN_G4_DIAG_LENGTH) != 0)
    {
      return;
    }

    /* Check cyclic sequence freshness (first valid frame initializes prev_seq) */
    bool seq_fresh = true;
    if (diag_seq_init == 0U)
    {
      diag_seq_init = 1U;
      diag_prev_seq = rx_msg.seq_cnt;
    }
    else if (rover_seq_is_fresh(rx_msg.seq_cnt, diag_prev_seq))
    {
      diag_prev_seq = rx_msg.seq_cnt;
    }
    else
    {
      seq_fresh = false;
    }

    taskENTER_CRITICAL();
    g_can_rx_log.diag_valid = 1U;
    g_can_rx_log.diag_fresh = seq_fresh ? 1U : 0U;
    g_can_rx_log.diag_msg   = rx_msg;
    taskEXIT_CRITICAL();
  }
  else if (hdr->Identifier == MINIROVER_CAN_G4_ESTOP_FRAME_ID)
  {
    uint8_t expected_crc = rover_crc8_can_compute(
      (uint16_t)hdr->Identifier,
      data,
      MINIROVER_CAN_G4_ESTOP_LENGTH - 1U
    );

    if (expected_crc == data[MINIROVER_CAN_G4_ESTOP_LENGTH - 1U])
    {
      struct minirover_can_g4_estop_t estop_msg;
      if (minirover_can_g4_estop_unpack(&estop_msg, data, MINIROVER_CAN_G4_ESTOP_LENGTH) == 0)
      {
        taskENTER_CRITICAL();
        g_can_rx_log.estop_valid = 1U;
        g_can_rx_log.estop_msg   = estop_msg;
        taskEXIT_CRITICAL();
      }
    }
    else
    {
      CAN_IncErrCnt();
      taskENTER_CRITICAL();
      g_can_rx_log.crc_err_seen    = 1U;
      g_can_rx_log.last_crc_err_id = (uint16_t)hdr->Identifier;
      taskEXIT_CRITICAL();
    }
  }
  else if (hdr->Identifier == MINIROVER_CAN_ESP32_DIAG_FRAME_ID)
  {
    uint8_t expected_crc = rover_crc8_can_compute(
      (uint16_t)hdr->Identifier,
      data,
      MINIROVER_CAN_ESP32_DIAG_LENGTH - 1U
    );

    if (expected_crc != data[MINIROVER_CAN_ESP32_DIAG_LENGTH - 1U])
    {
      CAN_IncErrCnt();
      taskENTER_CRITICAL();
      g_can_rx_log.crc_err_seen    = 1U;
      g_can_rx_log.last_crc_err_id = (uint16_t)hdr->Identifier;
      taskEXIT_CRITICAL();
      return;
    }

    struct minirover_can_esp32_diag_t esp_msg;
    if (minirover_can_esp32_diag_unpack(&esp_msg, data, MINIROVER_CAN_ESP32_DIAG_LENGTH) != 0)
    {
      return;
    }

    bool seq_fresh = true;
    if (esp_seq_init == 0U)
    {
      esp_seq_init = 1U;
      esp_prev_seq = esp_msg.seq_cnt;
    }
    else if (rover_seq_is_fresh(esp_msg.seq_cnt, esp_prev_seq))
    {
      esp_prev_seq = esp_msg.seq_cnt;
    }
    else
    {
      seq_fresh = false;
    }

    taskENTER_CRITICAL();
    g_can_rx_log.esp_valid = 1U;
    g_can_rx_log.esp_fresh = seq_fresh ? 1U : 0U;
    g_can_rx_log.esp_msg   = esp_msg;
    taskEXIT_CRITICAL();
  }
  else if (hdr->Identifier == MINIROVER_CAN_ESP32_JOYSTICK_FRAME_ID)
  {
    if (hdr->DataLength != FDCAN_DLC_BYTES_7)
    {
      CAN_IncErrCnt();
      return;
    }

    uint8_t expected_crc = rover_crc8_can_compute(
      (uint16_t)hdr->Identifier,
      data,
      MINIROVER_CAN_ESP32_JOYSTICK_LENGTH - 1U
    );

    if (expected_crc != data[MINIROVER_CAN_ESP32_JOYSTICK_LENGTH - 1U])
    {
      /* Bad CRC: discard frame without updating prev_seq or last_rx_tick */
      CAN_IncErrCnt();
      taskENTER_CRITICAL();
      g_can_rx_log.crc_err_seen    = 1U;
      g_can_rx_log.last_crc_err_id = (uint16_t)hdr->Identifier;
      taskEXIT_CRITICAL();
      return;
    }

    struct minirover_can_esp32_joystick_t joy_msg;
    if (minirover_can_esp32_joystick_unpack(&joy_msg, data, MINIROVER_CAN_ESP32_JOYSTICK_LENGTH) != 0)
    {
      return;
    }

    uint32_t now_tick = osKernelGetTickCount();
    bool seq_fresh = true;

    /* Allow clean seq re-sync after > 120 ms ESP32 outage/reboot; reject duplicates otherwise */
    if ((joy_seq_init == 0U) || ((now_tick - joy_last_tick) > ROVER_G0_WDG_TIMEOUT_MS))
    {
      joy_seq_init  = 1U;
      joy_prev_seq  = joy_msg.seq_cnt;
      joy_last_tick = now_tick;
    }
    else if (rover_seq_is_fresh(joy_msg.seq_cnt, joy_prev_seq))
    {
      joy_prev_seq  = joy_msg.seq_cnt;
      joy_last_tick = now_tick;
    }
    else
    {
      seq_fresh = false;
    }

    if (seq_fresh)
    {
      taskENTER_CRITICAL();
      g_can_rx_log.joy_seen         = 1U;
      g_can_rx_log.joy_fresh        = 1U;
      g_can_rx_log.joy_last_rx_tick = now_tick;
      g_can_rx_log.joy_msg          = joy_msg;
      taskEXIT_CRITICAL();

      /* ICD v5.0 §8.3: wake T_G4_Emergency immediately on BTN1 (btn_estop = 1) */
      if ((joy_msg.joy_valid != 0U) && (joy_msg.btn_estop != 0U) && (g_emergency_active == 0U))
      {
        (void)osThreadFlagsSet(T_G4_EmergencyHandle, EMERG_FLAG_BUTTON);
      }

      /*
       * ICD v5.0 §6.4: Rearm from EMERGENCY on BTN2 (Start) rising edge when
       * controller is valid, stick is centered, BTN1 is released, and thermal OK.
       */
      if ((g_emergency_active != 0U) &&
          (joy_msg.joy_valid != 0U) &&
          (joy_msg.btn_estop == 0U) &&
          (joy_msg.joy_x == 0) &&
          (joy_msg.joy_y == 0) &&
          (g_thermal_state == MINIROVER_CAN_G4_DIAG_THERMAL_STATE_THERMAL_OK_CHOICE) &&
          (joy_prev_rearm == 0U) && (joy_msg.btn_rearm != 0U))
      {
        g_emergency_active = 0U;
      }

      joy_prev_rearm = joy_msg.btn_rearm;
    }
    else
    {
      taskENTER_CRITICAL();
      g_can_rx_log.joy_fresh = 0U;
      taskEXIT_CRITICAL();
    }
  }
  else if (hdr->Identifier == MINIROVER_CAN_G0_ODOM_FRAME_ID)
  {
    if (hdr->DataLength != FDCAN_DLC_BYTES_8)
    {
      CAN_IncErrCnt();
      return;
    }

    uint8_t expected_crc = rover_crc8_can_compute(
      (uint16_t)hdr->Identifier,
      data,
      MINIROVER_CAN_G0_ODOM_LENGTH - 1U
    );

    if (expected_crc != data[MINIROVER_CAN_G0_ODOM_LENGTH - 1U])
    {
      CAN_IncErrCnt();
      taskENTER_CRITICAL();
      g_can_rx_log.crc_err_seen    = 1U;
      g_can_rx_log.last_crc_err_id = (uint16_t)hdr->Identifier;
      taskEXIT_CRITICAL();
      return;
    }

    struct minirover_can_g0_odom_t odom_msg;
    if (minirover_can_g0_odom_unpack(&odom_msg, data, MINIROVER_CAN_G0_ODOM_LENGTH) != 0)
    {
      return;
    }

    uint32_t now_tick = osKernelGetTickCount();
    bool seq_fresh = true;

    if ((odom_seq_init == 0U) || ((now_tick - odom_last_tick) > ROVER_G0_WDG_TIMEOUT_MS))
    {
      odom_seq_init  = 1U;
      odom_prev_seq  = odom_msg.seq_cnt;
      odom_last_tick = now_tick;
    }
    else if (rover_seq_is_fresh(odom_msg.seq_cnt, odom_prev_seq))
    {
      odom_prev_seq  = odom_msg.seq_cnt;
      odom_last_tick = now_tick;
    }
    else
    {
      seq_fresh = false;
    }

    taskENTER_CRITICAL();
    g_can_rx_log.odom_seen         = 1U;
    g_can_rx_log.odom_fresh        = seq_fresh ? 1U : 0U;
    if (seq_fresh)
    {
      g_can_rx_log.odom_last_rx_tick = now_tick;
      g_can_rx_log.odom_msg          = odom_msg;
    }
    taskEXIT_CRITICAL();
  }
}

void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)
{
  if ((hfdcan->Instance == FDCAN1) && ((RxFifo0ITs & FDCAN_IT_RX_FIFO0_NEW_MESSAGE) != 0U))
  {
    (void)osThreadFlagsSet(T_G4_CAN_RxHandle, CAN_RX_FLAG_NEW_MSG);
  }
}

void HAL_TIM_IC_CaptureCallback(TIM_HandleTypeDef *htim)
{
  SonarTdm_HandleCaptureIsr(htim);
}


/* USER CODE END Application */


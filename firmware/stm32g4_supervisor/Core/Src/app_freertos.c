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
#include "rover_protocol.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* Uncomment to compile with timed WCET stubs (RTSA deliverable) */
/* #define RTSA_STUB_MODE */

#define VDDA_APPLI_MV         (3300UL)  /**< Analog reference voltage VDDA [mV] */

/* T_G4_Temp_Health parameters (ICD v3.0 §2 & §8.3) */
#define TEMP_TASK_PERIOD_MS   (MINIROVER_CAN_G4_DIAG_CYCLE_TIME_MS) /**< Exact sampling period [ms] */
#define TEMP_LOG_DIVIDER      (5U)      /**< UART log every 5 cycles = 1000 ms */
#define TEMP_WARN_C           (50)      /**< Warning / derating enter threshold [degC] */
#define TEMP_WARN_HYST_C      (47)      /**< Warning exit hysteresis threshold [degC] */
#define TEMP_CRIT_C           (60)      /**< Critical thermal alarm threshold [degC] */
#define TEMP_CRIT_CYCLES      (15U)     /**< 15 * 200 ms = 3.0 s continuous (Section 4.9) */

/* Thread notification flags for T_G4_Emergency (Category B critical faults & BTN1 only) */
#define EMERG_FLAG_THERMAL    (1U << 0) /**< Critical thermal alarm (>= 60 C for 3.0 s) */
#define EMERG_FLAG_BUTTON     (1U << 1) /**< User E-Stop button (BTN1) */
#define EMERG_FLAG_CAN        (1U << 2) /**< Remote CAN_H7_ESTOP (0x009) received */
#define EMERG_FLAG_ALL        (EMERG_FLAG_THERMAL | EMERG_FLAG_BUTTON | EMERG_FLAG_CAN)

#ifdef RTSA_STUB_MODE
#define WCET_STUB_TEMP_US     (500U)    /**< RTSA stub WCET budget [us] */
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
static volatile uint8_t g_can_rx_err_cnt   = 0U; /**< Saturating CAN RX CRC/format error counter */
static volatile uint8_t g_emergency_active = 0U; /**< 1 while G4 EMERGENCY latch is active */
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
static void CAN_SendDiag(int32_t temp_c, uint8_t thermal_state, uint8_t err_cnt, uint8_t seq);
static void CAN_SendEstop(uint8_t stop_reason, uint8_t hard_lock, uint8_t seq);
static void CAN_HandleRxFrame(const FDCAN_RxHeaderTypeDef *hdr, const uint8_t *data);
/* USER CODE END FunctionPrototypes */

void StartTaskCanRx(void *argument);
void StartTaskTempHealth(void *argument);
void StartTaskEmergency(void *argument);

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

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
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

  uint32_t next_tick  = osKernelGetTickCount();
  uint32_t crit_cnt   = 0U;
  uint32_t log_div    = 0U;
  uint8_t  alarm_sent = 0U;
  uint8_t seq_cnt = 0U;

  char     line[80];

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

      CAN_SendDiag(temp_c, g_thermal_state, g_can_rx_err_cnt, seq_cnt++);

      /* Log temperature over UART every 1 second (5 cycles * 200 ms) */
      log_div++;
      if (log_div >= TEMP_LOG_DIVIDER)
      {
        log_div = 0U;
        const char *st_str = (g_thermal_state == MINIROVER_CAN_G4_DIAG_THERMAL_STATE_THERMAL_CRIT_CHOICE) ? "CRIT" :
                             (g_thermal_state == MINIROVER_CAN_G4_DIAG_THERMAL_STATE_THERMAL_WARN_CHOICE) ? "WARN" : "OK";
        snprintf(line, sizeof(line),
                 "[TEMP] raw=%4lu | T=%ld C | state=%s\r\n",
                 (unsigned long)adc_raw, (long)temp_c, st_str);
        UART_Log(line);
        HAL_GPIO_TogglePin(LD2_GPIO_Port, LD2_Pin);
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

      /* Repeat CAN_G4_ESTOP every 20 ms while EMERGENCY remains latched (ICD v3.0 §4.2) */
      uint32_t next_tick = osKernelGetTickCount();
      while (g_emergency_active != 0U)
      {
        next_tick += MINIROVER_CAN_G4_ESTOP_CYCLE_TIME_MS;
        osDelayUntil(next_tick);
        CAN_SendEstop(reason, 0U, estop_seq++);
      }
    }
  }
  /* USER CODE END StartTaskEmergency */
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

  return HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &tx_hdr, data);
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

/**
 * @brief  Validate ICD v3.0 CRC-8 and sequence freshness, then decode incoming CAN frames.
 * @param  hdr  Pointer to received FDCAN header.
 * @param  data Pointer to received payload buffer (up to CAN_MAX_DLC bytes).
 */
static void CAN_HandleRxFrame(const FDCAN_RxHeaderTypeDef *hdr, const uint8_t *data)
{
  static uint8_t diag_seq_init = 0U;
  static uint8_t diag_prev_seq = 0U;
  static uint8_t esp_seq_init  = 0U;
  static uint8_t esp_prev_seq  = 0U;
  static uint8_t esp_log_div   = 0U;
  char line[120];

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
      if (g_can_rx_err_cnt < 255U)
      {
        g_can_rx_err_cnt++;
      }
      UART_Log("[CAN_RX] ID=0x50A | CRC=ERR (discarded)\r\n");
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

    snprintf(line, sizeof(line),
             "[CAN_RX] ID=0x%03lX | seq=%3u (%s) | T=%d C | state=%u | CRC=OK\r\n",
             (unsigned long)hdr->Identifier,
             (unsigned int)rx_msg.seq_cnt,
             seq_fresh ? "OK" : "STALE",
             (int)(rx_msg.temp_g4 / CAN_TEMP_SCALE_CC),
             (unsigned int)rx_msg.thermal_state);
    UART_Log(line);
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
        snprintf(line, sizeof(line),
                 "[CAN_RX] ID=0x%03lX (ESTOP) | seq=%3u | reason=%u | lock=%u | CRC=OK\r\n",
                 (unsigned long)hdr->Identifier,
                 (unsigned int)estop_msg.seq_cnt,
                 (unsigned int)estop_msg.stop_reason,
                 (unsigned int)estop_msg.hard_lock);
        UART_Log(line);
      }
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
      if (g_can_rx_err_cnt < 255U)
      {
        g_can_rx_err_cnt++;
      }
      UART_Log("[CAN_RX] ID=0x513 (ESP32) | CRC=ERR (discarded)\r\n");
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

    /* Log ESP32 gateway diagnostic summary every 1 s (5 * 200 ms) or on stale seq */
    esp_log_div++;
    if ((esp_log_div >= 5U) || !seq_fresh)
    {
      esp_log_div = 0U;
      snprintf(line, sizeof(line),
               "[CAN_RX] ID=0x513 (ESP32) | seq=%3u (%s) | master=%u | g0=%u | uart=%u | bt=%u | err=%u/%u | CRC=OK\r\n",
               (unsigned int)esp_msg.seq_cnt,
               seq_fresh ? "OK" : "STALE",
               (unsigned int)esp_msg.active_master_node,
               (unsigned int)esp_msg.g0_alive,
               (unsigned int)esp_msg.uart_link_ok,
               (unsigned int)esp_msg.bt_joy_connected,
               (unsigned int)esp_msg.can_err_cnt,
               (unsigned int)esp_msg.uart_err_cnt);
      UART_Log(line);
    }
  }
}

void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)
{
  if ((hfdcan->Instance == FDCAN1) && ((RxFifo0ITs & FDCAN_IT_RX_FIFO0_NEW_MESSAGE) != 0U))
  {
    (void)osThreadFlagsSet(T_G4_CAN_RxHandle, CAN_RX_FLAG_NEW_MSG);
  }
}


/* USER CODE END Application */


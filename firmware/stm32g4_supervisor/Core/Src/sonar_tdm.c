/**
 * @file    sonar_tdm.c
 * @brief   Time-Division Multiplexed (TDM) driver for 3x HC-SR04 ultrasonic
 *          sensors on NUCLEO-G474RE using TIM1 Input Capture (1 us/tick).
 *
 *          Hardware hardening & measurement classification (ICD v5.0 §4.3, 0x412):
 *          - Dynamic TIM1 prescaler calibration to 1 MHz (independent of PCLK2).
 *          - Hardware digital IC filter (SONAR_TDM_IC_FILTER) + RISING->FALLING
 *            polarity switching in ISR (immune to ISR latency edge misreads).
 *          - Sub-80 us spikes are rejected without aborting the slot (up to
 *            SONAR_TDM_MAX_GLITCHES per slot, preventing interrupt storms).
 *          - ECHO stuck HIGH before TRIG, ECHO never rises within 25 ms, or
 *            glitch storm -> 4094 (SENSOR_FAULT), valid = 0 (debounced over
 *            SONAR_TDM_FAULT_DEBOUNCE consecutive pings on healthy channels).
 *          - ECHO rises and stays HIGH > 25 ms or dist > 400 cm
 *                                          -> 4095 (NO_ECHO),      valid = 1
 *          - Valid echo within 1..400 cm   -> dist_cm,             valid = 1
 *
 * @author  Team MiniRover (RTSA / EDC / AES)
 * @date    2026-12-16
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
#include "sonar_tdm.h"
#include "FreeRTOS.h"
#include "task.h"
#include <string.h>

/* Private constants ---------------------------------------------------------*/
#define SONAR_TDM_NONE            (0xFFU)  /**< Sentinel when no channel is armed */
#define SONAR_TDM_ALL_INIT_MASK   (0x07U)  /**< Bitmask when all 3 channels have >= 1 ping */
#define SONAR_US_PER_CM           (58U)    /**< Round-trip speed of sound ~58 us/cm */
#define SONAR_ROUND_HALF_US       (29U)    /**< Half-cm offset for integer rounding */
#define SONAR_TDM_TRIG_LOOP_GUARD (10000U) /**< Safety cap on 12 us TRIG loop (prevents deadlock) */

#define SONAR_VAL_SENSOR_FAULT    (MINIROVER_CAN_G4_SONARS_SONAR_FRONT_CM_SENSOR_FAULT_CHOICE)
#define SONAR_VAL_NO_ECHO         (MINIROVER_CAN_G4_SONARS_SONAR_FRONT_CM_NO_ECHO_CHOICE)

#define SONAR_MOV_EXIT_MIN_CM     (SONAR_MOV_MIN_DIST_CM - SONAR_MOV_HYST_CM) /**< 140 cm */
#define SONAR_MOV_EXIT_MAX_CM     (SONAR_MOV_MAX_DIST_CM + SONAR_MOV_HYST_CM) /**< 310 cm */

/* Private types -------------------------------------------------------------*/

/**
 * @brief Static hardware descriptor for one HC-SR04 channel.
 */
typedef struct {
  GPIO_TypeDef          *trig_port;
  uint16_t               trig_pin;
  GPIO_TypeDef          *echo_port;
  uint16_t               echo_pin;
  uint32_t               tim_ch;
  HAL_TIM_ActiveChannel  hal_active_ch;
  uint32_t               tim_it;
  uint32_t               tim_flag;
  uint32_t               tim_of_flag;
} SonarHwChannel_t;

/**
 * @brief Internal FSM state for REQ-OBB-14 moving-obstacle tracking.
 */
typedef enum {
  MOV_STATE_IDLE       = 0U,
  MOV_STATE_FIRST_SEEN = 1U,
  MOV_STATE_ACTIVE     = 2U
} MovTrackerState_t;

typedef struct {
  MovTrackerState_t state;
  uint8_t           first_id;
  uint8_t           second_id;
  uint32_t          first_tick_ms;
  uint32_t          active_tick_ms;
  uint8_t           prev_in_band[SONAR_TDM_COUNT];
  uint8_t           out_streak[SONAR_TDM_COUNT];
} MovTracker_t;

/* Hardware channel table (indexed by SonarId_t: 0=L, 1=F, 2=R) --------------*/
static const SonarHwChannel_t k_sonar_hw[SONAR_TDM_COUNT] = {
  /* SONAR_ID_LEFT (0): TRIG = PB10 (D6), ECHO = PA8 (D7, TIM1_CH1, AF6) */
  {
    .trig_port     = SONAR_L_TRIG_GPIO_Port,
    .trig_pin      = SONAR_L_TRIG_Pin,
    .echo_port     = GPIOA,
    .echo_pin      = GPIO_PIN_8,
    .tim_ch        = TIM_CHANNEL_1,
    .hal_active_ch = HAL_TIM_ACTIVE_CHANNEL_1,
    .tim_it        = TIM_IT_CC1,
    .tim_flag      = TIM_FLAG_CC1,
    .tim_of_flag   = TIM_FLAG_CC1OF
  },
  /* SONAR_ID_FRONT (1): TRIG = PB4 (D5), ECHO = PA9 (D8, TIM1_CH2, AF6) */
  {
    .trig_port     = SONAR_F_TRIG_GPIO_Port,
    .trig_pin      = SONAR_F_TRIG_Pin,
    .echo_port     = GPIOA,
    .echo_pin      = GPIO_PIN_9,
    .tim_ch        = TIM_CHANNEL_2,
    .hal_active_ch = HAL_TIM_ACTIVE_CHANNEL_2,
    .tim_it        = TIM_IT_CC2,
    .tim_flag      = TIM_FLAG_CC2,
    .tim_of_flag   = TIM_FLAG_CC2OF
  },
  /* SONAR_ID_RIGHT (2): TRIG = PB5 (D4), ECHO = PA10 (D2, TIM1_CH3, AF6) */
  {
    .trig_port     = SONAR_R_TRIG_GPIO_Port,
    .trig_pin      = SONAR_R_TRIG_Pin,
    .echo_port     = GPIOA,
    .echo_pin      = GPIO_PIN_10,
    .tim_ch        = TIM_CHANNEL_3,
    .hal_active_ch = HAL_TIM_ACTIVE_CHANNEL_3,
    .tim_it        = TIM_IT_CC3,
    .tim_flag      = TIM_FLAG_CC3,
    .tim_of_flag   = TIM_FLAG_CC3OF
  }
};

/* Private variables ---------------------------------------------------------*/
static TIM_HandleTypeDef  *s_htim              = NULL;
static osThreadId_t        s_owner_task        = NULL;

/* ISR-shared capture state for the currently armed TDM slot */
static volatile uint8_t    s_active_idx        = SONAR_TDM_NONE;
static volatile uint8_t    s_rise_seen         = 0U;
static volatile uint8_t    s_capture_done      = 0U;
static volatile uint8_t    s_glitch_cnt        = 0U;
static volatile uint8_t    s_glitch_abort      = 0U;
static volatile uint16_t   s_t_rise            = 0U;
static volatile uint16_t   s_pulse_us          = 0U;

/* Cross-task control flags for REQ-OBB-14 tracker gating */
static volatile uint8_t    s_tracking_enabled  = 1U;
static volatile uint8_t    s_tracker_reset_req = 0U;

/* TDM round-robin state, fault debouncer & shared telemetry snapshot */
static uint8_t             s_next_idx          = (uint8_t)SONAR_ID_LEFT;
static uint8_t             s_init_mask         = 0U;
static uint8_t             s_fault_streak[SONAR_TDM_COUNT];
static SonarTdm_Snapshot_t s_snapshot;
static MovTracker_t        s_mov_trk;

/* Private function prototypes -----------------------------------------------*/
static void SonarTdm_ConfigureTimer(TIM_HandleTypeDef *htim);
static void SonarTdm_SetEdgePolarity(TIM_HandleTypeDef *htim,
                                     const SonarHwChannel_t *hw,
                                     uint32_t polarity);
static void SonarTdm_HandleGlitchInIsr(TIM_HandleTypeDef *htim,
                                       const SonarHwChannel_t *hw);
static void SonarTdm_MeasureChannel(uint8_t idx, uint16_t *out_dist_cm, uint8_t *out_valid);
static SonarMovDir_t SonarTdm_UpdateMovingTracker(const SonarTdm_Snapshot_t *snap,
                                                  uint8_t updated_idx,
                                                  uint32_t now_ms);
static bool SonarTdm_IsClearBeyond300(const SonarTdm_Snapshot_t *snap, uint8_t idx);
static bool SonarTdm_AnyBelowOverride(const SonarTdm_Snapshot_t *snap);

/* Public functions ----------------------------------------------------------*/

void SonarTdm_Init(TIM_HandleTypeDef *htim, osThreadId_t owner_task)
{
  s_htim              = htim;
  s_owner_task        = owner_task;
  s_active_idx        = SONAR_TDM_NONE;
  s_rise_seen         = 0U;
  s_capture_done      = 0U;
  s_glitch_cnt        = 0U;
  s_glitch_abort      = 0U;
  s_next_idx          = (uint8_t)SONAR_ID_LEFT;
  s_init_mask         = 0U;
  s_tracking_enabled  = 1U;
  s_tracker_reset_req = 0U;

  memset(s_fault_streak, 0, sizeof(s_fault_streak));
  memset(&s_mov_trk, 0, sizeof(s_mov_trk));
  s_mov_trk.state = MOV_STATE_IDLE;

  taskENTER_CRITICAL();
  for (uint8_t i = 0U; i < SONAR_TDM_COUNT; i++)
  {
    s_snapshot.dist_cm[i] = SONAR_VAL_SENSOR_FAULT;
    s_snapshot.valid[i]   = 0U;
  }
  s_snapshot.last_id        = (uint8_t)SONAR_ID_LEFT;
  s_snapshot.ready          = 0U;
  s_snapshot.mov_dir        = SONAR_MOV_NONE;
  s_snapshot.last_update_ms = osKernelGetTickCount();
  taskEXIT_CRITICAL();

  /* Ensure all TRIG pins start LOW */
  for (uint8_t i = 0U; i < SONAR_TDM_COUNT; i++)
  {
    HAL_GPIO_WritePin(k_sonar_hw[i].trig_port, k_sonar_hw[i].trig_pin, GPIO_PIN_RESET);
  }

  /* Calibrate TIM1 to exact 1 MHz and configure filtered RISING IC channels */
  if (s_htim != NULL)
  {
    SonarTdm_ConfigureTimer(s_htim);
  }
}

void SonarTdm_Step(SonarTdm_Snapshot_t *out_snap)
{
  if (s_htim == NULL)
  {
    return;
  }

  uint8_t  idx         = s_next_idx;
  uint16_t raw_dist_cm = SONAR_VAL_SENSOR_FAULT;
  uint8_t  raw_valid   = 0U;

  SonarTdm_MeasureChannel(idx, &raw_dist_cm, &raw_valid);

  uint32_t now_ms = osKernelGetTickCount();

  /* Read current snapshot and consume any pending supervisor tracker control */
  SonarTdm_Snapshot_t local_snap;
  uint8_t track_en;
  uint8_t reset_req;

  taskENTER_CRITICAL();
  local_snap          = s_snapshot;
  track_en            = s_tracking_enabled;
  reset_req           = s_tracker_reset_req;
  s_tracker_reset_req = 0U;
  taskEXIT_CRITICAL();

  /* Apply fault debounce on previously healthy channels (boot faults report immediately) */
  uint8_t ch_bit     = (uint8_t)(1U << idx);
  bool    was_inited = ((s_init_mask & ch_bit) != 0U);

  if (raw_valid != 0U)
  {
    s_fault_streak[idx]     = 0U;
    local_snap.dist_cm[idx] = raw_dist_cm;
    local_snap.valid[idx]   = 1U;
  }
  else
  {
    if (s_fault_streak[idx] < SONAR_TDM_FAULT_DEBOUNCE)
    {
      s_fault_streak[idx]++;
    }

    if (!was_inited || (local_snap.valid[idx] == 0U) ||
        (s_fault_streak[idx] >= SONAR_TDM_FAULT_DEBOUNCE))
    {
      local_snap.dist_cm[idx] = SONAR_VAL_SENSOR_FAULT;
      local_snap.valid[idx]   = 0U;
    }
    /* Else: single transient glitch on a healthy channel -> hold previous valid reading */
  }

  s_init_mask              |= ch_bit;
  local_snap.ready          = (s_init_mask == SONAR_TDM_ALL_INIT_MASK) ? 1U : 0U;
  local_snap.last_id        = idx;
  local_snap.last_update_ms = now_ms;

  /* Evaluate REQ-OBB-14 tracker only when enabled and after initial boot sweep */
  if ((reset_req != 0U) || (track_en == 0U))
  {
    memset(&s_mov_trk, 0, sizeof(s_mov_trk));
    s_mov_trk.state    = MOV_STATE_IDLE;
    local_snap.mov_dir = SONAR_MOV_NONE;
  }
  else if (local_snap.ready != 0U)
  {
    local_snap.mov_dir = SonarTdm_UpdateMovingTracker(&local_snap, idx, now_ms);
  }
  else
  {
    local_snap.mov_dir = SONAR_MOV_NONE;
  }

  /* Publish atomically (re-check gating in case supervisor disabled mid-step) */
  taskENTER_CRITICAL();
  if ((s_tracking_enabled == 0U) || (s_tracker_reset_req != 0U))
  {
    local_snap.mov_dir = SONAR_MOV_NONE;
  }
  s_snapshot = local_snap;
  taskEXIT_CRITICAL();

  if (out_snap != NULL)
  {
    *out_snap = local_snap;
  }

  /* Advance TDM round-robin slot: Left (0) -> Front (1) -> Right (2) -> Left */
  s_next_idx = (uint8_t)((idx + 1U) % SONAR_TDM_COUNT);
}

void SonarTdm_GetSnapshot(SonarTdm_Snapshot_t *out_snap)
{
  if (out_snap == NULL)
  {
    return;
  }

  taskENTER_CRITICAL();
  *out_snap = s_snapshot;
  taskEXIT_CRITICAL();
}

void SonarTdm_SetTrackingEnabled(bool enabled)
{
  taskENTER_CRITICAL();
  s_tracking_enabled = enabled ? 1U : 0U;
  if (!enabled)
  {
    s_tracker_reset_req = 1U;
    s_snapshot.mov_dir  = SONAR_MOV_NONE;
  }
  taskEXIT_CRITICAL();
}

void SonarTdm_ResetTracker(void)
{
  taskENTER_CRITICAL();
  s_tracker_reset_req = 1U;
  s_snapshot.mov_dir  = SONAR_MOV_NONE;
  taskEXIT_CRITICAL();
}

void SonarTdm_HandleCaptureIsr(TIM_HandleTypeDef *htim)
{
  if ((htim == NULL) || (s_htim == NULL) || (htim->Instance != s_htim->Instance))
  {
    return;
  }

  uint8_t idx = s_active_idx;
  if (idx >= SONAR_TDM_COUNT)
  {
    return;
  }

  const SonarHwChannel_t *hw = &k_sonar_hw[idx];
  if (htim->Channel != hw->hal_active_ch)
  {
    return;
  }

  uint32_t captured = HAL_TIM_ReadCapturedValue(htim, hw->tim_ch);

  if (s_rise_seen == 0U)
  {
    /* Hardware-qualified rising edge marks start of ECHO pulse */
    s_t_rise    = (uint16_t)captured;
    s_rise_seen = 1U;

    /* Switch capture hardware to falling edge to measure pulse width */
    SonarTdm_SetEdgePolarity(htim, hw, TIM_INPUTCHANNELPOLARITY_FALLING);

    /*
     * If ECHO already returned LOW during ISR entry latency (and no falling
     * capture was latched), the pulse was shorter than ISR latency (<< 80 us).
     * Treat it as a glitch and re-arm RISING so the real echo is not missed.
     */
    if ((HAL_GPIO_ReadPin(hw->echo_port, hw->echo_pin) == GPIO_PIN_RESET) &&
        (__HAL_TIM_GET_FLAG(htim, hw->tim_flag) == RESET))
    {
      SonarTdm_HandleGlitchInIsr(htim, hw);
    }
  }
  else
  {
    /* Hardware-qualified falling edge: 16-bit wrap-safe pulse width [us] */
    uint16_t width_us = (uint16_t)((uint16_t)captured - s_t_rise);

    if (width_us < SONAR_TDM_MIN_VALID_US)
    {
      /* Reject sub-80 us electrical glitch without aborting the TDM slot */
      SonarTdm_HandleGlitchInIsr(htim, hw);
      return;
    }

    s_pulse_us     = width_us;
    s_capture_done = 1U;

    /* Mask further interrupts on this channel until the task stops IC cleanly */
    __HAL_TIM_DISABLE_IT(htim, hw->tim_it);

    if (s_owner_task != NULL)
    {
      (void)osThreadFlagsSet(s_owner_task, SONAR_TDM_FLAG_ECHO_DONE);
    }
  }
}

/* Private functions ---------------------------------------------------------*/

/**
 * @brief  Calibrate TIM1 to 1 MHz (1 us/tick) from live APB2 timer clock and
 *         reconfigure CH1..CH3 with hardware digital filtering and RISING edge.
 * @param  htim Pointer to TIM1 handle.
 */
static void SonarTdm_ConfigureTimer(TIM_HandleTypeDef *htim)
{
  /* TIM1 sits on APB2; timer clock doubles whenever APB2 prescaler != 1 */
  uint32_t tim_clk_hz = HAL_RCC_GetPCLK2Freq();
  if ((RCC->CFGR & RCC_CFGR_PPRE2) != RCC_CFGR_PPRE2_DIV1)
  {
    tim_clk_hz *= 2UL;
  }

  uint32_t psc = (tim_clk_hz >= 1000000UL) ? ((tim_clk_hz / 1000000UL) - 1UL) : 0UL;
  if (psc > 0xFFFFUL)
  {
    psc = 0xFFFFUL;
  }

  __HAL_TIM_DISABLE(htim);
  __HAL_TIM_SET_PRESCALER(htim, psc);
  htim->Init.Prescaler = psc;
  /* Force immediate reload of PSC shadow register via UG and clear UIF */
  htim->Instance->EGR = TIM_EGR_UG;
  __HAL_TIM_CLEAR_FLAG(htim, TIM_FLAG_UPDATE);

  TIM_IC_InitTypeDef ic_cfg = {0};
  ic_cfg.ICPolarity  = TIM_INPUTCHANNELPOLARITY_RISING;
  ic_cfg.ICSelection = TIM_ICSELECTION_DIRECTTI;
  ic_cfg.ICPrescaler = TIM_ICPSC_DIV1;
  ic_cfg.ICFilter    = SONAR_TDM_IC_FILTER;

  for (uint8_t i = 0U; i < SONAR_TDM_COUNT; i++)
  {
    (void)HAL_TIM_IC_Stop_IT(htim, k_sonar_hw[i].tim_ch);
    (void)HAL_TIM_IC_ConfigChannel(htim, &ic_cfg, k_sonar_hw[i].tim_ch);
    __HAL_TIM_CLEAR_FLAG(htim, k_sonar_hw[i].tim_flag | k_sonar_hw[i].tim_of_flag);
  }
}

/**
 * @brief  Safely reprogram capture polarity on one active TIM1 channel.
 * @param  htim     Pointer to TIM1 handle.
 * @param  hw       Hardware channel descriptor.
 * @param  polarity TIM_INPUTCHANNELPOLARITY_RISING or TIM_INPUTCHANNELPOLARITY_FALLING.
 */
static void SonarTdm_SetEdgePolarity(TIM_HandleTypeDef *htim,
                                     const SonarHwChannel_t *hw,
                                     uint32_t polarity)
{
  /* RM0440: disable CCxE before updating CCxP/CCxNP polarity bits in CCER */
  TIM_CCxChannelCmd(htim->Instance, hw->tim_ch, TIM_CCx_DISABLE);
  __HAL_TIM_SET_CAPTUREPOLARITY(htim, hw->tim_ch, polarity);
  __HAL_TIM_CLEAR_FLAG(htim, hw->tim_flag | hw->tim_of_flag);
  TIM_CCxChannelCmd(htim->Instance, hw->tim_ch, TIM_CCx_ENABLE);
}

/**
 * @brief  Handle a sub-80 us glitch inside TIM1 CC ISR with interrupt-storm guard.
 * @param  htim Pointer to TIM1 handle.
 * @param  hw   Hardware channel descriptor.
 */
static void SonarTdm_HandleGlitchInIsr(TIM_HandleTypeDef *htim,
                                       const SonarHwChannel_t *hw)
{
  s_rise_seen = 0U;
  s_glitch_cnt++;

  if (s_glitch_cnt >= SONAR_TDM_MAX_GLITCHES)
  {
    /* Persistent chatter/oscillation on ECHO: abort slot cleanly as SENSOR_FAULT */
    s_glitch_abort = 1U;
    __HAL_TIM_DISABLE_IT(htim, hw->tim_it);
    if (s_owner_task != NULL)
    {
      (void)osThreadFlagsSet(s_owner_task, SONAR_TDM_FLAG_ECHO_DONE);
    }
  }
  else
  {
    /* Re-arm rising edge so the genuine HC-SR04 echo (~450 us after TRIG) is caught */
    SonarTdm_SetEdgePolarity(htim, hw, TIM_INPUTCHANNELPOLARITY_RISING);
  }
}

/**
 * @brief  Trigger a single HC-SR04 channel and classify its raw echo response.
 * @param  idx         Sensor index (0=L, 1=F, 2=R).
 * @param  out_dist_cm Output distance [cm] or special code (4094/4095).
 * @param  out_valid   Output raw validity flag (1=healthy, 0=SENSOR_FAULT).
 */
static void SonarTdm_MeasureChannel(uint8_t idx, uint16_t *out_dist_cm, uint8_t *out_valid)
{
  const SonarHwChannel_t *hw = &k_sonar_hw[idx];

  /* Pre-check: ECHO stuck HIGH before TRIG indicates a faulty/shorted sensor */
  if (HAL_GPIO_ReadPin(hw->echo_port, hw->echo_pin) == GPIO_PIN_SET)
  {
    *out_dist_cm = SONAR_VAL_SENSOR_FAULT;
    *out_valid   = 0U;
    return;
  }

  /* Reset ISR capture state and force initial RISING polarity before arming */
  s_rise_seen    = 0U;
  s_capture_done = 0U;
  s_glitch_cnt   = 0U;
  s_glitch_abort = 0U;
  s_t_rise       = 0U;
  s_pulse_us     = 0U;
  s_active_idx   = idx;

  __HAL_TIM_SET_CAPTUREPOLARITY(s_htim, hw->tim_ch, TIM_INPUTCHANNELPOLARITY_RISING);
  (void)osThreadFlagsClear(SONAR_TDM_FLAG_ECHO_DONE);

  /*
   * Keep the scheduler suspended ONLY across the ~12 us TRIG pulse + IC arming
   * so higher-priority tasks cannot preempt mid-trigger and miss ECHO rising.
   * Hardware interrupts remain enabled (blocking term B_i ~ 15..20 us for RTA).
   */
  vTaskSuspendAll();

  /*
   * HAL_TIM_IC_Stop_IT() disables CEN when the last CC channel turns off,
   * so explicitly re-enable TIM1 before timing the 12 us TRIG pulse.
   */
  __HAL_TIM_ENABLE(s_htim);

  HAL_GPIO_WritePin(hw->trig_port, hw->trig_pin, GPIO_PIN_SET);
  uint16_t t_start = (uint16_t)__HAL_TIM_GET_COUNTER(s_htim);
  uint32_t guard   = SONAR_TDM_TRIG_LOOP_GUARD;
  while ((((uint16_t)((uint16_t)__HAL_TIM_GET_COUNTER(s_htim) - t_start)) < SONAR_TDM_TRIG_PULSE_US) &&
         (guard > 0U))
  {
    guard--;
  }
  HAL_GPIO_WritePin(hw->trig_port, hw->trig_pin, GPIO_PIN_RESET);

  HAL_StatusTypeDef ic_status = HAL_ERROR;
  if (guard > 0U)
  {
    /* Clear any stale capture/overcapture flags before enabling CC interrupt */
    __HAL_TIM_CLEAR_FLAG(s_htim, hw->tim_flag | hw->tim_of_flag);
    ic_status = HAL_TIM_IC_Start_IT(s_htim, hw->tim_ch);
  }

  (void)xTaskResumeAll();

  if ((guard == 0U) || (ic_status != HAL_OK))
  {
    /* Timer stopped or HAL IC channel stuck BUSY -> recover cleanly as FAULT */
    (void)HAL_TIM_IC_Stop_IT(s_htim, hw->tim_ch);
    __DSB();
    s_active_idx = SONAR_TDM_NONE;
    *out_dist_cm = SONAR_VAL_SENSOR_FAULT;
    *out_valid   = 0U;
    return;
  }

  /* Block at 0% CPU until falling edge ISR fires or 25 ms window expires */
  (void)osThreadFlagsWait(SONAR_TDM_FLAG_ECHO_DONE, osFlagsWaitAny, SONAR_TDM_ECHO_TIMEOUT_MS);

  /* Disarm channel and enforce memory barrier before reading ISR outputs */
  (void)HAL_TIM_IC_Stop_IT(s_htim, hw->tim_ch);
  __DSB();
  s_active_idx = SONAR_TDM_NONE;

  uint8_t  done         = s_capture_done;
  uint8_t  rise_seen    = s_rise_seen;
  uint8_t  glitch_abort = s_glitch_abort;
  uint16_t pulse_us     = s_pulse_us;

  if (glitch_abort != 0U)
  {
    /* Excessive glitch chatter on ECHO -> faulty/noisy sensor */
    *out_dist_cm = SONAR_VAL_SENSOR_FAULT;
    *out_valid   = 0U;
  }
  else if (done != 0U)
  {
    if (pulse_us < SONAR_TDM_MIN_VALID_US)
    {
      *out_dist_cm = SONAR_VAL_SENSOR_FAULT;
      *out_valid   = 0U;
    }
    else
    {
      uint16_t dist_cm = (uint16_t)((pulse_us + SONAR_ROUND_HALF_US) / SONAR_US_PER_CM);
      if (dist_cm > SONAR_TDM_MAX_RANGE_CM)
      {
        *out_dist_cm = SONAR_VAL_NO_ECHO;
        *out_valid   = 1U;
      }
      else
      {
        *out_dist_cm = dist_cm;
        *out_valid   = 1U;
      }
    }
  }
  else if (rise_seen != 0U)
  {
    /* Sensor responded (ECHO rose) but no object returned an echo within 25 ms */
    *out_dist_cm = SONAR_VAL_NO_ECHO;
    *out_valid   = 1U;
  }
  else
  {
    /* ECHO never rose after TRIG -> sensor disconnected, unpowered, or failed */
    *out_dist_cm = SONAR_VAL_SENSOR_FAULT;
    *out_valid   = 0U;
  }
}

/**
 * @brief  Check if a sensor is healthy and clear beyond 300 cm + hysteresis
 *         (NO_ECHO = 4095 counts as clear).
 */
static bool SonarTdm_IsClearBeyond300(const SonarTdm_Snapshot_t *snap, uint8_t idx)
{
  return (snap->valid[idx] != 0U) && (snap->dist_cm[idx] > SONAR_MOV_EXIT_MAX_CM);
}

/**
 * @brief  Check if any healthy sonar sees an obstacle closer than 75 cm (REQ-OBB-14 override).
 */
static bool SonarTdm_AnyBelowOverride(const SonarTdm_Snapshot_t *snap)
{
  for (uint8_t i = 0U; i < SONAR_TDM_COUNT; i++)
  {
    if ((snap->valid[i] != 0U) && (snap->dist_cm[i] < SONAR_MOV_OVERRIDE_CM))
    {
      return true;
    }
  }
  return false;
}

/**
 * @brief  Update the REQ-OBB-14 moving-obstacle tracker on each TDM measurement.
 *
 *         Detects sequential entry into [150, 300] cm (with +/-10 cm exit
 *         hysteresis and 2-ping exit debounce against static-wall jitter) across
 *         two distinct sonars with 180 ms <= dt <= 3000 ms:
 *         - L->F or L->R => SONAR_MOV_EVADE_LEFT
 *         - R->F or R->L => SONAR_MOV_EVADE_RIGHT
 *         - F->R         => SONAR_MOV_EVADE_LEFT
 *         - F->L         => SONAR_MOV_EVADE_RIGHT
 *
 *         Evade holds until first_id, second_id, and FRONT are all clear
 *         (> 310 cm) or SONAR_MOV_HOLD_MAX_MS (1500 ms) elapses.
 */
static SonarMovDir_t SonarTdm_UpdateMovingTracker(const SonarTdm_Snapshot_t *snap,
                                                  uint8_t updated_idx,
                                                  uint32_t now_ms)
{
  bool raw_in_enter = (snap->valid[updated_idx] != 0U) &&
                      (snap->dist_cm[updated_idx] >= SONAR_MOV_MIN_DIST_CM) &&
                      (snap->dist_cm[updated_idx] <= SONAR_MOV_MAX_DIST_CM);

  bool raw_in_hold  = (snap->valid[updated_idx] != 0U) &&
                      (snap->dist_cm[updated_idx] >= SONAR_MOV_EXIT_MIN_CM) &&
                      (snap->dist_cm[updated_idx] <= SONAR_MOV_EXIT_MAX_CM);

  bool entered = false;
  if (s_mov_trk.prev_in_band[updated_idx] == 0U)
  {
    if (raw_in_enter)
    {
      s_mov_trk.prev_in_band[updated_idx] = 1U;
      s_mov_trk.out_streak[updated_idx]   = 0U;
      entered                             = true;
    }
  }
  else
  {
    if (raw_in_hold)
    {
      s_mov_trk.out_streak[updated_idx] = 0U;
    }
    else
    {
      s_mov_trk.out_streak[updated_idx]++;
      if (s_mov_trk.out_streak[updated_idx] >= SONAR_MOV_EXIT_DEBOUNCE)
      {
        s_mov_trk.prev_in_band[updated_idx] = 0U;
        s_mov_trk.out_streak[updated_idx]   = 0U;
      }
    }
  }

  /* Safety override: any sonar < 75 cm cancels dynamic evade immediately */
  if (SonarTdm_AnyBelowOverride(snap))
  {
    s_mov_trk.state = MOV_STATE_IDLE;
    return SONAR_MOV_NONE;
  }

  switch (s_mov_trk.state)
  {
    case MOV_STATE_IDLE:
      if (entered)
      {
        s_mov_trk.first_id      = updated_idx;
        s_mov_trk.first_tick_ms = now_ms;
        s_mov_trk.state         = MOV_STATE_FIRST_SEEN;
      }
      return SONAR_MOV_NONE;

    case MOV_STATE_FIRST_SEEN:
      if ((now_ms - s_mov_trk.first_tick_ms) > SONAR_MOV_DT_MAX_MS)
      {
        /* Correlation window expired */
        if (entered)
        {
          s_mov_trk.first_id      = updated_idx;
          s_mov_trk.first_tick_ms = now_ms;
        }
        else
        {
          s_mov_trk.state = MOV_STATE_IDLE;
        }
        return SONAR_MOV_NONE;
      }

      if (entered)
      {
        if (updated_idx == s_mov_trk.first_id)
        {
          /* Same sensor re-entered band cleanly: refresh arrival timestamp */
          s_mov_trk.first_tick_ms = now_ms;
          return SONAR_MOV_NONE;
        }

        uint32_t dt_ms = now_ms - s_mov_trk.first_tick_ms;
        if (dt_ms < SONAR_MOV_DT_MIN_MS)
        {
          /* Too fast (< 180 ms): wide static obstacle spanning adjacent cones */
          s_mov_trk.state = MOV_STATE_IDLE;
          return SONAR_MOV_NONE;
        }

        /* Valid moving obstacle: select evade direction per ICD v5.0 section 2.2 */
        SonarMovDir_t dir = SONAR_MOV_NONE;
        if (s_mov_trk.first_id == (uint8_t)SONAR_ID_LEFT)
        {
          dir = SONAR_MOV_EVADE_LEFT;
        }
        else if (s_mov_trk.first_id == (uint8_t)SONAR_ID_RIGHT)
        {
          dir = SONAR_MOV_EVADE_RIGHT;
        }
        else
        {
          /* First detection was Front: evade opposite to the second sensor */
          dir = (updated_idx == (uint8_t)SONAR_ID_RIGHT) ? SONAR_MOV_EVADE_LEFT
                                                         : SONAR_MOV_EVADE_RIGHT;
        }

        s_mov_trk.second_id      = updated_idx;
        s_mov_trk.active_tick_ms = now_ms;
        s_mov_trk.state          = MOV_STATE_ACTIVE;
        return dir;
      }
      return SONAR_MOV_NONE;

    case MOV_STATE_ACTIVE:
      if (((now_ms - s_mov_trk.active_tick_ms) >= SONAR_MOV_HOLD_MAX_MS) ||
          (SonarTdm_IsClearBeyond300(snap, s_mov_trk.first_id) &&
           SonarTdm_IsClearBeyond300(snap, s_mov_trk.second_id) &&
           SonarTdm_IsClearBeyond300(snap, (uint8_t)SONAR_ID_FRONT)))
      {
        s_mov_trk.state = MOV_STATE_IDLE;
        return SONAR_MOV_NONE;
      }
      return snap->mov_dir;

    default:
      s_mov_trk.state = MOV_STATE_IDLE;
      return SONAR_MOV_NONE;
  }
}

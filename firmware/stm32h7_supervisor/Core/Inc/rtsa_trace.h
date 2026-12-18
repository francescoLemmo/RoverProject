/**
 * @file    rtsa_trace.h
 * @brief   DWT->CYCCNT WCET measurement and RTSA_STUB_MODE busy-wait helpers
 *          for STM32H725IGT6 (Cortex-M7 @ 275 MHz, ICD v5.0 section 8).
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

#ifndef RTSA_TRACE_H
#define RTSA_TRACE_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include <stdint.h>
#include "stm32h7xx_hal.h"

/* Uncomment (or define via compiler -DRTSA_STUB_MODE) for RTSA stub delivery */
/* #define RTSA_STUB_MODE */

/** @brief Task indices matching ICD v5.0 section 8.2 (7 H7 tasks). */
typedef enum {
  H7_TASK_EMERGENCY  = 0,
  H7_TASK_CAN_RX     = 1,
  H7_TASK_MEMS       = 2,
  H7_TASK_SUPERVISOR = 3,
  H7_TASK_TOF_PERCEP = 4,
  H7_TASK_HEALTH     = 5,
  H7_TASK_SDLOG      = 6,
  H7_TASK_COUNT      = 7
} H7_TaskId_t;

/** @brief Per-task measured execution-time statistics [microseconds]. */
typedef struct {
  uint32_t last_us;
  uint32_t max_us;
  uint32_t runs;
} H7_WcetStat_t;

extern volatile H7_WcetStat_t g_h7_wcet[H7_TASK_COUNT];

/**
 * @brief Enable Cortex-M7 DWT cycle counter (CYCCNT) for sub-microsecond WCET.
 */
static inline void RTSA_DwtInit(void)
{
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->CYCCNT       = 0U;
  DWT->CTRL        |= DWT_CTRL_CYCCNTENA_Msk;
}

/**
 * @brief Read raw CPU cycle counter.
 * @return Current DWT->CYCCNT value.
 */
static inline uint32_t RTSA_DwtNow(void)
{
  return DWT->CYCCNT;
}

/**
 * @brief Record elapsed microseconds for a task activation.
 * @param id          Task identifier.
 * @param start_cycle Cycle count captured at job entry.
 */
static inline void RTSA_RecordWcet(H7_TaskId_t id, uint32_t start_cycle)
{
  uint32_t cycles = DWT->CYCCNT - start_cycle;
  uint32_t mhz    = SystemCoreClock / 1000000U;
  uint32_t us     = (mhz > 0U) ? (cycles / mhz) : 0U;

  if (id < H7_TASK_COUNT)
  {
    g_h7_wcet[id].last_us = us;
    if (us > g_h7_wcet[id].max_us)
    {
      g_h7_wcet[id].max_us = us;
    }
    g_h7_wcet[id].runs++;
  }
}

/**
 * @brief Deterministic CPU busy-wait for RTSA_STUB_MODE WCET budgets.
 * @param us Duration to spin in microseconds.
 */
static inline void RTSA_BusyWaitUs(uint32_t us)
{
  uint32_t start  = DWT->CYCCNT;
  uint32_t target = us * (SystemCoreClock / 1000000U);
  while ((DWT->CYCCNT - start) < target)
  {
    __NOP();
  }
}

#ifdef __cplusplus
}
#endif

#endif /* RTSA_TRACE_H */

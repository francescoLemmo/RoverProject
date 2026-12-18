/**
 * @file    stm32h7xx_it.c
 * @brief   Interrupt Service Routines for STM32H725IGT6 supervisor.
 *          Routes EXTI1 (PB1, HW-184 MCP2515 INT) and TIM6 (HAL timebase).
 * @author  Team ConFiG
 * @date    2026-12-17
 *
 * @note    Manually written / adapted from STSW-ROBKIT1-1 stm32h7xx_it.c.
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
#include "main.h"
#include "stm32h7xx_it.h"

/* External variables --------------------------------------------------------*/
extern TIM_HandleTypeDef htim6;

/* Cortex-M7 Core Exception Handlers -----------------------------------------*/

void NMI_Handler(void)
{
  H7_LED_RED_ON();
  while (1)
  {
  }
}

void HardFault_Handler(void)
{
  H7_LED_RED_ON();
  while (1)
  {
  }
}

void MemManage_Handler(void)
{
  H7_LED_RED_ON();
  while (1)
  {
  }
}

void BusFault_Handler(void)
{
  H7_LED_RED_ON();
  while (1)
  {
  }
}

void UsageFault_Handler(void)
{
  H7_LED_RED_ON();
  while (1)
  {
  }
}

void DebugMon_Handler(void)
{
}

/* STM32H7xx Peripheral Interrupt Handlers -----------------------------------*/

/**
 * @brief EXTI Line 1 interrupt handler (PB1 <- HW-184 MCP2515 INT).
 */
void EXTI1_IRQHandler(void)
{
  HAL_GPIO_EXTI_IRQHandler(PB1_CAN_INT_Pin);
}

/**
 * @brief TIM6 interrupt handler (1 ms HAL tick timebase).
 */
void TIM6_DAC_IRQHandler(void)
{
  HAL_TIM_IRQHandler(&htim6);
}

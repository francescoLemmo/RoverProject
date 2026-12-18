/**
 * @file    gpio.c
 * @brief   GPIO initialization for STM32H725IGT6 supervisor (STEVAL-ROBKIT1-1).
 *          Configures SPI5 CS (PD10 idle HIGH), HW-184 INT (PB1 EXTI1 falling),
 *          onboard LEDs, and J1 isolation (PA0/PA1/PE15 High-Z).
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
#include "gpio.h"

/**
 * @brief Initialize GPIO pins and EXTI1 interrupt for HW-184 MCP2515 INT.
 */
void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};

  /* Enable required GPIO port clocks */
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOE_CLK_ENABLE();
  __HAL_RCC_GPIOF_CLK_ENABLE();
  __HAL_RCC_GPIOG_CLK_ENABLE();
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOJ_CLK_ENABLE();
  __HAL_RCC_GPIOK_CLK_ENABLE();

  /* Initial output levels BEFORE enabling outputs */
  /* Active-LOW LEDs start OFF (HIGH) */
  HAL_GPIO_WritePin(GPIOC, PC7_LED2_GREEN_Pin | PC8_LED1_RED_Pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(PG8_LED3_YELLOW_GPIO_Port, PG8_LED3_YELLOW_Pin, GPIO_PIN_SET);

  /* MCP2515 CS (PD10, active-LOW) MUST idle HIGH */
  HAL_GPIO_WritePin(PD10_SHRD_SPI5_CS_GPIO_Port, PD10_SHRD_SPI5_CS_Pin, GPIO_PIN_SET);

  /* Configure onboard LEDs (PC7 Green, PC8 Red, PG8 Yellow) */
  GPIO_InitStruct.Pin   = PC7_LED2_GREEN_Pin | PC8_LED1_RED_Pin;
  GPIO_InitStruct.Mode  = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull  = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  GPIO_InitStruct.Pin   = PG8_LED3_YELLOW_Pin;
  GPIO_InitStruct.Mode  = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull  = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(PG8_LED3_YELLOW_GPIO_Port, &GPIO_InitStruct);

  /* Configure SPI5 Chip Select: PD10 (GPIO40 Pin 24) */
  GPIO_InitStruct.Pin   = PD10_SHRD_SPI5_CS_Pin;
  GPIO_InitStruct.Mode  = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull  = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  HAL_GPIO_Init(PD10_SHRD_SPI5_CS_GPIO_Port, &GPIO_InitStruct);

  /* Configure HW-184 MCP2515 INT: PB1 (GPIO40 Pin 15), active-LOW falling EXTI1.
   * Pull is NOPULL because external 1k/2k divider (or level shifter) drives PB1. */
  GPIO_InitStruct.Pin  = PB1_CAN_INT_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(PB1_CAN_INT_GPIO_Port, &GPIO_InitStruct);

  /* J1 Isolation (ICD v5.0 section 1.5):
   * Keep UART4 (PA0/PA1) in Analog High-Z and PE15 motor reset in Input High-Z
   * so H7 never interferes with ESP32-S3 <-> G0 UART2 or resets G0. */
  GPIO_InitStruct.Pin  = PA0_MTR_BRD_UART4_TXD_Pin | PA1_MTR_BRD_UART4_RXD_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_ANALOG;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  GPIO_InitStruct.Pin  = PE15_MTR_BRD_GPIO_RST_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(PE15_MTR_BRD_GPIO_RST_Port, &GPIO_InitStruct);

  /* Enable EXTI1 interrupt at FreeRTOS-safe priority 5
   * (matches configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY = 5) */
  HAL_NVIC_SetPriority(PB1_CAN_INT_EXTI_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(PB1_CAN_INT_EXTI_IRQn);
}

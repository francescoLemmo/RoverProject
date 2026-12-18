/**
 * @file    main.c
 * @brief   Entry point and STM32H725IGT6 clock/MPU initialization for the
 *          Mini Rover Primary Supervisor (STEVAL-ROBKIT1-1, ICD v5.0).
 * @author  Team ConFiG
 * @date    2026-12-17
 *
 * @note    Clock tree & MPU_Config adapted from STSW-ROBKIT1-1 Robkit_Control
 *          (275 MHz SYSCLK, 137.5 MHz APB1/SPI5 kernel clock, Direct SMPS).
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
#include "cmsis_os.h"
#include "gpio.h"
#include "spi.h"
#include "usart.h"
#include "adc.h"

/* Private function prototypes -----------------------------------------------*/
static void MPU_Config(void);
static void SystemClock_Config(void);
static void PeriphCommonClock_Config(void);
void MX_FREERTOS_Init(void);

/**
 * @brief Application entry point.
 * @return Never returns once FreeRTOS scheduler starts.
 */
int main(void)
{
  MPU_Config();
  SCB_EnableICache();
  SCB_EnableDCache();

  HAL_Init();

  SystemClock_Config();
  PeriphCommonClock_Config();

  /* Initialize bring-up peripherals (J1 UART4 intentionally excluded) */
  MX_GPIO_Init();
  MX_SPI5_Init();
  MX_USART3_UART_Init();
  MX_ADC3_Init();

  /* Initialize FreeRTOS kernel, run MCP2515 self-test, and launch tasks */
  osKernelInitialize();
  MX_FREERTOS_Init();
  osKernelStart();

  while (1)
  {
  }
}

/**
 * @brief Configure STM32H725IGT6 system clocks (HSE 25 MHz -> 275 MHz SYSCLK,
 *        D2PCLK1/APB1 = 137.5 MHz, Direct SMPS supply).
 */
static void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  HAL_PWREx_ConfigSupply(PWR_DIRECT_SMPS_SUPPLY);
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE0);
  while (!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY))
  {
  }

  RCC_OscInitStruct.OscillatorType      = RCC_OSCILLATORTYPE_HSI | RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState            = RCC_HSE_ON;
  RCC_OscInitStruct.HSIState            = RCC_HSI_DIV8;
  RCC_OscInitStruct.HSICalibrationValue = 64U;
  RCC_OscInitStruct.PLL.PLLState        = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource       = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM            = 2U;
  RCC_OscInitStruct.PLL.PLLN            = 44U;
  RCC_OscInitStruct.PLL.PLLP            = 1U;
  RCC_OscInitStruct.PLL.PLLQ            = 5U;
  RCC_OscInitStruct.PLL.PLLR            = 2U;
  RCC_OscInitStruct.PLL.PLLRGE          = RCC_PLL1VCIRANGE_3;
  RCC_OscInitStruct.PLL.PLLVCOSEL       = RCC_PLL1VCOWIDE;
  RCC_OscInitStruct.PLL.PLLFRACN        = 0U;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  RCC_ClkInitStruct.ClockType      = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK |
                                     RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2 |
                                     RCC_CLOCKTYPE_D3PCLK1 | RCC_CLOCKTYPE_D1PCLK1;
  RCC_ClkInitStruct.SYSCLKSource   = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.SYSCLKDivider  = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.AHBCLKDivider  = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB3CLKDivider = RCC_APB3_DIV2;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_APB1_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_APB2_DIV2;
  RCC_ClkInitStruct.APB4CLKDivider = RCC_APB4_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_3) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
 * @brief Configure PLL2 and CKPER common peripheral clocks (ADC3, CKPER).
 */
static void PeriphCommonClock_Config(void)
{
  RCC_PeriphCLKInitTypeDef PeriphClkInitStruct = {0};

  PeriphClkInitStruct.PeriphClockSelection = RCC_PERIPHCLK_ADC | RCC_PERIPHCLK_CKPER;
  PeriphClkInitStruct.PLL2.PLL2M           = 25U;
  PeriphClkInitStruct.PLL2.PLL2N           = 266U;
  PeriphClkInitStruct.PLL2.PLL2P           = 2U;
  PeriphClkInitStruct.PLL2.PLL2Q           = 2U;
  PeriphClkInitStruct.PLL2.PLL2R           = 1U;
  PeriphClkInitStruct.PLL2.PLL2RGE         = RCC_PLL2VCIRANGE_0;
  PeriphClkInitStruct.PLL2.PLL2VCOSEL      = RCC_PLL2VCOMEDIUM;
  PeriphClkInitStruct.PLL2.PLL2FRACN       = 0U;
  PeriphClkInitStruct.CkperClockSelection  = RCC_CLKPSOURCE_HSI;
  PeriphClkInitStruct.AdcClockSelection    = RCC_ADCCLKSOURCE_PLL2;

  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInitStruct) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
 * @brief Default STM32H7 MPU region protecting peripheral space from speculation.
 */
static void MPU_Config(void)
{
  MPU_Region_InitTypeDef MPU_InitStruct = {0};

  HAL_MPU_Disable();

  MPU_InitStruct.Enable           = MPU_REGION_ENABLE;
  MPU_InitStruct.Number           = MPU_REGION_NUMBER0;
  MPU_InitStruct.BaseAddress      = 0x0U;
  MPU_InitStruct.Size             = MPU_REGION_SIZE_4GB;
  MPU_InitStruct.SubRegionDisable = 0x87U;
  MPU_InitStruct.TypeExtField     = MPU_TEX_LEVEL0;
  MPU_InitStruct.AccessPermission = MPU_REGION_FULL_ACCESS;
  MPU_InitStruct.DisableExec      = MPU_INSTRUCTION_ACCESS_DISABLE;
  MPU_InitStruct.IsShareable      = MPU_ACCESS_SHAREABLE;
  MPU_InitStruct.IsCacheable      = MPU_ACCESS_NOT_CACHEABLE;
  MPU_InitStruct.IsBufferable     = MPU_ACCESS_NOT_BUFFERABLE;

  HAL_MPU_ConfigRegion(&MPU_InitStruct);
  HAL_MPU_Enable(MPU_PRIVILEGED_DEFAULT);
}

/**
 * @brief TIM6 1 ms period elapsed callback driving HAL_IncTick().
 * @param htim Timer handle.
 */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  if (htim->Instance == TIM6)
  {
    HAL_IncTick();
  }
}

/**
 * @brief Fatal error handler: turns on RED LED and halts.
 */
void Error_Handler(void)
{
  __disable_irq();
  H7_LED_RED_ON();
  while (1)
  {
  }
}

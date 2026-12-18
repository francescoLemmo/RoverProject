/**
 * @file    spi.c
 * @brief   SPI5 peripheral initialization for HW-184 (MCP2515) on GPIO40.
 *          Configured to 8-bit, CPOL=0, CPHA=0, Prescaler /32 (~4.30 MHz from
 *          137.5 MHz D2PCLK1), software CS on PD10, NSSPMode DISABLE.
 * @author  Team ConFiG
 * @date    2026-12-17
 *
 * @note    Manually written module (adapted from STSW-ROBKIT1-1 spi.c).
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
#include "spi.h"

SPI_HandleTypeDef hspi5;

/**
 * @brief Initialize SPI5 for MCP2515 communication (ICD v5.0 section 1.5).
 */
void MX_SPI5_Init(void)
{
  hspi5.Instance                        = SPI5;
  hspi5.Init.Mode                       = SPI_MODE_MASTER;
  hspi5.Init.Direction                  = SPI_DIRECTION_2LINES;
  hspi5.Init.DataSize                   = SPI_DATASIZE_8BIT;
  hspi5.Init.CLKPolarity                = SPI_POLARITY_LOW;
  hspi5.Init.CLKPhase                   = SPI_PHASE_1EDGE;
  hspi5.Init.NSS                        = SPI_NSS_SOFT;
  hspi5.Init.BaudRatePrescaler          = SPI_BAUDRATEPRESCALER_32;
  hspi5.Init.FirstBit                   = SPI_FIRSTBIT_MSB;
  hspi5.Init.TIMode                     = SPI_TIMODE_DISABLE;
  hspi5.Init.CRCCalculation             = SPI_CRCCALCULATION_DISABLE;
  hspi5.Init.CRCPolynomial              = 0x0U;
  hspi5.Init.NSSPMode                   = SPI_NSS_PULSE_DISABLE;
  hspi5.Init.NSSPolarity                = SPI_NSS_POLARITY_LOW;
  hspi5.Init.FifoThreshold              = SPI_FIFO_THRESHOLD_01DATA;
  hspi5.Init.TxCRCInitializationPattern = SPI_CRC_INITIALIZATION_ALL_ZERO_PATTERN;
  hspi5.Init.RxCRCInitializationPattern = SPI_CRC_INITIALIZATION_ALL_ZERO_PATTERN;
  hspi5.Init.MasterSSIdleness           = SPI_MASTER_SS_IDLENESS_00CYCLE;
  hspi5.Init.MasterInterDataIdleness    = SPI_MASTER_INTERDATA_IDLENESS_00CYCLE;
  hspi5.Init.MasterReceiverAutoSusp     = SPI_MASTER_RX_AUTOSUSP_DISABLE;
  hspi5.Init.MasterKeepIOState          = SPI_MASTER_KEEP_IO_STATE_ENABLE;
  hspi5.Init.IOSwap                     = SPI_IO_SWAP_DISABLE;

  if (HAL_SPI_Init(&hspi5) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
 * @brief HAL SPI MSP initialization (clocks & AF5 pins for SPI5).
 * @param spiHandle Pointer to SPI handle.
 */
void HAL_SPI_MspInit(SPI_HandleTypeDef *spiHandle)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  RCC_PeriphCLKInitTypeDef PeriphClkInitStruct = {0};

  if (spiHandle->Instance == SPI5)
  {
    /* SPI5 kernel clock = D2PCLK1 (137.5 MHz) -> /32 = 4.297 MHz (< 10 MHz max) */
    PeriphClkInitStruct.PeriphClockSelection = RCC_PERIPHCLK_SPI5;
    PeriphClkInitStruct.Spi45ClockSelection  = RCC_SPI45CLKSOURCE_D2PCLK1;
    if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInitStruct) != HAL_OK)
    {
      Error_Handler();
    }

    __HAL_RCC_SPI5_CLK_ENABLE();
    __HAL_RCC_GPIOJ_CLK_ENABLE();
    __HAL_RCC_GPIOK_CLK_ENABLE();

    /* SPI5 GPIO Configuration (GPIO40 header):
     * PJ10 -> SPI5_MOSI (Pin 19)
     * PJ11 -> SPI5_MISO (Pin 21)
     * PK0  -> SPI5_SCK  (Pin 23) */
    GPIO_InitStruct.Pin       = PJ10_SHRD_SPI5_MOSI_Pin | PJ11_SHRD_SPI5_MISO_Pin;
    GPIO_InitStruct.Mode      = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull      = GPIO_NOPULL;
    GPIO_InitStruct.Speed     = GPIO_SPEED_FREQ_VERY_HIGH;
    GPIO_InitStruct.Alternate = GPIO_AF5_SPI5;
    HAL_GPIO_Init(GPIOJ, &GPIO_InitStruct);

    GPIO_InitStruct.Pin       = PK0_SHRD_SPI5_SCK_Pin;
    GPIO_InitStruct.Mode      = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull      = GPIO_NOPULL;
    GPIO_InitStruct.Speed     = GPIO_SPEED_FREQ_VERY_HIGH;
    GPIO_InitStruct.Alternate = GPIO_AF5_SPI5;
    HAL_GPIO_Init(PK0_SHRD_SPI5_SCK_GPIO_Port, &GPIO_InitStruct);
  }
}

/**
 * @brief HAL SPI MSP de-initialization.
 * @param spiHandle Pointer to SPI handle.
 */
void HAL_SPI_MspDeInit(SPI_HandleTypeDef *spiHandle)
{
  if (spiHandle->Instance == SPI5)
  {
    __HAL_RCC_SPI5_CLK_DISABLE();
    HAL_GPIO_DeInit(GPIOJ, PJ10_SHRD_SPI5_MOSI_Pin | PJ11_SHRD_SPI5_MISO_Pin);
    HAL_GPIO_DeInit(PK0_SHRD_SPI5_SCK_GPIO_Port, PK0_SHRD_SPI5_SCK_Pin);
  }
}

/**
 * @file    adc.c
 * @brief   ADC3 initialization and VBAT reading (PF5 / ADC3_INP4, 12-bit).
 *          Upgraded from ST's stock 8-bit/2.5-cycle config to 12-bit and
 *          64.5-cycle sampling time per ICD v5.0 section 1.5 item 6.
 * @author  Team ConFiG
 * @date    2026-12-17
 *
 * @note    Manually written module (adapted from STSW-ROBKIT1-1 adc.c).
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
#include "adc.h"

/* Private defines -----------------------------------------------------------*/
#define H7_ADC3_FULL_SCALE      (4095.0f)  /**< 12-bit ADC3 full-scale count */
#define H7_ADC3_VREF_V          (2.50f)    /**< VREFBUF SCALE0 internal reference [V] */
#define H7_VBAT_DIVIDER_FACTOR  (2.20f)    /**< Schematic Figure 3: (12k + 10k) / 10k */

ADC_HandleTypeDef hadc3;

/**
 * @brief Initialize ADC3 on PF5 (ADC3_INP4) at 12-bit resolution.
 */
void MX_ADC3_Init(void)
{
  ADC_ChannelConfTypeDef sConfig = {0};

  hadc3.Instance                      = ADC3;
  hadc3.Init.ClockPrescaler           = ADC_CLOCK_SYNC_PCLK_DIV4;
  hadc3.Init.Resolution               = ADC_RESOLUTION_12B;
  hadc3.Init.DataAlign                = ADC3_DATAALIGN_RIGHT;
  hadc3.Init.ScanConvMode             = ADC_SCAN_DISABLE;
  hadc3.Init.EOCSelection             = ADC_EOC_SINGLE_CONV;
  hadc3.Init.LowPowerAutoWait         = DISABLE;
  hadc3.Init.ContinuousConvMode       = DISABLE;
  hadc3.Init.NbrOfConversion          = 1U;
  hadc3.Init.DiscontinuousConvMode    = DISABLE;
  hadc3.Init.ExternalTrigConv         = ADC_SOFTWARE_START;
  hadc3.Init.ExternalTrigConvEdge     = ADC_EXTERNALTRIGCONVEDGE_NONE;
  hadc3.Init.DMAContinuousRequests    = DISABLE;
  hadc3.Init.SamplingMode             = ADC_SAMPLING_MODE_NORMAL;
  hadc3.Init.ConversionDataManagement = ADC_CONVERSIONDATA_DR;
  hadc3.Init.Overrun                  = ADC_OVR_DATA_PRESERVED;
  hadc3.Init.LeftBitShift             = ADC_LEFTBITSHIFT_NONE;
  hadc3.Init.OversamplingMode         = DISABLE;
  hadc3.Init.Oversampling.Ratio       = ADC3_OVERSAMPLING_RATIO_2;

  if (HAL_ADC_Init(&hadc3) != HAL_OK)
  {
    Error_Handler();
  }

  (void)HAL_ADCEx_Calibration_Start(&hadc3, ADC_CALIB_OFFSET, ADC_SINGLE_ENDED);

  sConfig.Channel                = ADC_CHANNEL_4;
  sConfig.Rank                   = ADC_REGULAR_RANK_1;
  sConfig.SamplingTime           = ADC3_SAMPLETIME_247CYCLES_5;
  sConfig.SingleDiff             = ADC_SINGLE_ENDED;
  sConfig.OffsetNumber           = ADC_OFFSET_NONE;
  sConfig.Offset                 = 0U;
  sConfig.OffsetSignedSaturation = DISABLE;
  sConfig.OffsetSign             = ADC3_OFFSET_SIGN_NEGATIVE;

  if (HAL_ADC_ConfigChannel(&hadc3, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
 * @brief HAL ADC MSP initialization (PF5 analog input).
 * @param adcHandle Pointer to ADC handle.
 */
void HAL_ADC_MspInit(ADC_HandleTypeDef *adcHandle)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};

  if (adcHandle->Instance == ADC3)
  {
    __HAL_RCC_ADC3_CLK_ENABLE();
    __HAL_RCC_GPIOF_CLK_ENABLE();

    GPIO_InitStruct.Pin  = PF5_VBAT_ADC3_INP4_Pin;
    GPIO_InitStruct.Mode = GPIO_MODE_ANALOG;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(PF5_VBAT_ADC3_INP4_Port, &GPIO_InitStruct);
  }
}

/**
 * @brief HAL ADC MSP de-initialization.
 * @param adcHandle Pointer to ADC handle.
 */
void HAL_ADC_MspDeInit(ADC_HandleTypeDef *adcHandle)
{
  if (adcHandle->Instance == ADC3)
  {
    __HAL_RCC_ADC3_CLK_DISABLE();
    HAL_GPIO_DeInit(PF5_VBAT_ADC3_INP4_Port, PF5_VBAT_ADC3_INP4_Pin);
  }
}

/**
 * @brief Sample VBAT once and return value in 0.1 V units (for 0x519 CAN_H7_DIAG).
 * @return Battery voltage in 0.1 V units, saturated to 255 (0 on error).
 */
uint8_t H7_ADC3_ReadVbatDeciVolt(void)
{
  uint32_t raw;
  float vbat_v;
  uint32_t dv;

  if (HAL_ADC_Start(&hadc3) != HAL_OK)
  {
    return 0U;
  }
  if (HAL_ADC_PollForConversion(&hadc3, 10U) != HAL_OK)
  {
    (void)HAL_ADC_Stop(&hadc3);
    return 0U;
  }

  raw = HAL_ADC_GetValue(&hadc3);
  (void)HAL_ADC_Stop(&hadc3);

  vbat_v = ((float)raw * (H7_ADC3_VREF_V / H7_ADC3_FULL_SCALE)) * H7_VBAT_DIVIDER_FACTOR;
  dv     = (uint32_t)(vbat_v * 10.0f + 0.5f);

  return (dv > 255U) ? 255U : (uint8_t)dv;
}

/**
 * @file    adc.h
 * @brief   ADC3 battery voltage sensing interface (PF5 / ADC3_INP4, 12-bit).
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

#ifndef ADC_H
#define ADC_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

extern ADC_HandleTypeDef hadc3;

/**
 * @brief Initialize ADC3 Channel 4 (PF5) at 12-bit with long sampling time.
 */
void MX_ADC3_Init(void);

/**
 * @brief Sample battery voltage VBAT in tenths of a volt (0.1 V LSB for 0x519).
 * @return Battery voltage in 0.1 V units (0 on ADC error).
 */
uint8_t H7_ADC3_ReadVbatDeciVolt(void);

#ifdef __cplusplus
}
#endif

#endif /* ADC_H */

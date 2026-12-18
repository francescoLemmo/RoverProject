/**
 * @file    main.h
 * @brief   Top-level header and board pinout definitions for STM32H725IGT6
 *          primary supervisor (STEVAL-ROBKIT1-1, ICD v5.0).
 * @author  Team ConFiG
 * @date    2026-12-17
 *
 * @note    Manually written / adapted from STSW-ROBKIT1-1 Robkit_Control.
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

#ifndef MAIN_H
#define MAIN_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "stm32h7xx_hal.h"

/* Exported functions prototypes ---------------------------------------------*/
void Error_Handler(void);

/* Board LEDs (active-LOW on STEVAL-ROBKIT1-1) -------------------------------*/
#define PC8_LED1_RED_Pin              GPIO_PIN_8
#define PC8_LED1_RED_GPIO_Port        GPIOC
#define PC7_LED2_GREEN_Pin            GPIO_PIN_7
#define PC7_LED2_GREEN_GPIO_Port      GPIOC
#define PG8_LED3_YELLOW_Pin           GPIO_PIN_8
#define PG8_LED3_YELLOW_GPIO_Port     GPIOG

#define H7_LED_RED_ON()    HAL_GPIO_WritePin(PC8_LED1_RED_GPIO_Port,    PC8_LED1_RED_Pin,    GPIO_PIN_RESET)
#define H7_LED_RED_OFF()   HAL_GPIO_WritePin(PC8_LED1_RED_GPIO_Port,    PC8_LED1_RED_Pin,    GPIO_PIN_SET)
#define H7_LED_RED_TOG()   HAL_GPIO_TogglePin(PC8_LED1_RED_GPIO_Port,   PC8_LED1_RED_Pin)

#define H7_LED_GREEN_ON()  HAL_GPIO_WritePin(PC7_LED2_GREEN_GPIO_Port,  PC7_LED2_GREEN_Pin,  GPIO_PIN_RESET)
#define H7_LED_GREEN_OFF() HAL_GPIO_WritePin(PC7_LED2_GREEN_GPIO_Port,  PC7_LED2_GREEN_Pin,  GPIO_PIN_SET)
#define H7_LED_GREEN_TOG() HAL_GPIO_TogglePin(PC7_LED2_GREEN_GPIO_Port, PC7_LED2_GREEN_Pin)

#define H7_LED_YEL_ON()    HAL_GPIO_WritePin(PG8_LED3_YELLOW_GPIO_Port, PG8_LED3_YELLOW_Pin, GPIO_PIN_RESET)
#define H7_LED_YEL_OFF()   HAL_GPIO_WritePin(PG8_LED3_YELLOW_GPIO_Port, PG8_LED3_YELLOW_Pin, GPIO_PIN_SET)
#define H7_LED_YEL_TOG()   HAL_GPIO_TogglePin(PG8_LED3_YELLOW_GPIO_Port,PG8_LED3_YELLOW_Pin)

/* HW-184 (MCP2515 + TJA1050) on GPIO40 Header (SPI5 + PB1 EXTI1) ------------*/
#define PJ10_SHRD_SPI5_MOSI_Pin       GPIO_PIN_10   /**< GPIO40 Pin 19 -> HW-184 SI  */
#define PJ10_SHRD_SPI5_MOSI_GPIO_Port GPIOJ
#define PJ11_SHRD_SPI5_MISO_Pin       GPIO_PIN_11   /**< GPIO40 Pin 21 <- HW-184 SO  (5V->3.3V divider) */
#define PJ11_SHRD_SPI5_MISO_GPIO_Port GPIOJ
#define PK0_SHRD_SPI5_SCK_Pin         GPIO_PIN_0    /**< GPIO40 Pin 23 -> HW-184 SCK */
#define PK0_SHRD_SPI5_SCK_GPIO_Port   GPIOK
#define PD10_SHRD_SPI5_CS_Pin         GPIO_PIN_10   /**< GPIO40 Pin 24 -> HW-184 CS  (active-LOW) */
#define PD10_SHRD_SPI5_CS_GPIO_Port   GPIOD
#define PB1_CAN_INT_Pin               GPIO_PIN_1    /**< GPIO40 Pin 15 <- HW-184 INT (active-LOW, 5V->3.3V divider) */
#define PB1_CAN_INT_GPIO_Port         GPIOB
#define PB1_CAN_INT_EXTI_IRQn         EXTI1_IRQn

/* J1 Connector Isolation (H7 <-> G0 motor board, ICD v5.0 section 1.5) ------*/
#define PA0_MTR_BRD_UART4_TXD_Pin     GPIO_PIN_0    /**< Kept High-Z (Analog) to avoid bus clash with ESP32 */
#define PA0_MTR_BRD_UART4_TXD_Port    GPIOA
#define PA1_MTR_BRD_UART4_RXD_Pin     GPIO_PIN_1    /**< Kept High-Z (Analog) to avoid bus clash with ESP32 */
#define PA1_MTR_BRD_UART4_RXD_Port    GPIOA
#define PE15_MTR_BRD_GPIO_RST_Pin     GPIO_PIN_15   /**< Kept Input/High-Z so H7 fault never resets G0 */
#define PE15_MTR_BRD_GPIO_RST_Port    GPIOE

/* Debug Console VCP (ST-Link Virtual COM Port, USART3) ----------------------*/
#define PD8_VCP_USART3_TX_Pin         GPIO_PIN_8
#define PD8_VCP_USART3_TX_GPIO_Port   GPIOD
#define PD9_VCP_USART3_RX_Pin         GPIO_PIN_9
#define PD9_VCP_USART3_RX_GPIO_Port   GPIOD

/* Onboard Sensors Reserved Pins (Phase 2: ToF SPI3, MEMS I2C1, VBAT ADC3) ---*/
#define PA15_IMG_TOF_SPI3_NSS_Pin     GPIO_PIN_15
#define PA15_IMG_TOF_SPI3_NSS_Port    GPIOA
#define PC10_IMG_TOF_SPI3_SCK_Pin     GPIO_PIN_10
#define PC10_IMG_TOF_SPI3_SCK_Port    GPIOC
#define PC11_IMG_TOF_SPI3_MISO_Pin    GPIO_PIN_11
#define PC11_IMG_TOF_SPI3_MISO_Port   GPIOC
#define PB5_IMG_TOF_SPI3_MOSI_Pin     GPIO_PIN_5
#define PB5_IMG_TOF_SPI3_MOSI_Port    GPIOB
#define PF5_VBAT_ADC3_INP4_Pin        GPIO_PIN_5
#define PF5_VBAT_ADC3_INP4_Port       GPIOF

#ifdef __cplusplus
}
#endif

#endif /* MAIN_H */

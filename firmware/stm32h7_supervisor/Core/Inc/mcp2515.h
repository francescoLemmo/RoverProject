/**
 * @file    mcp2515.h
 * @brief   MCP2515 Classic CAN 2.0A SPI controller driver for HW-184 module
 *          (8.000 MHz crystal, 250 kbps, 75% sample point, ICD v5.0 section 1.4).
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

#ifndef MCP2515_H
#define MCP2515_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include <stdint.h>
#include <stdbool.h>
#include "stm32h7xx_hal.h"

/* Exported types ------------------------------------------------------------*/

/** @brief MCP2515 driver status codes. */
typedef enum {
  MCP2515_OK           = 0,  /**< Operation succeeded */
  MCP2515_ERR_SPI      = -1, /**< HAL SPI transport error */
  MCP2515_ERR_MODE     = -2, /**< Failed to enter requested CANSTAT OPMOD */
  MCP2515_ERR_TX_BUSY  = -3, /**< All 3 TX buffers busy */
  MCP2515_ERR_NO_MSG   = -4, /**< No message pending in RXB0 or RXB1 */
  MCP2515_ERR_PARAM    = -5, /**< Invalid argument (ID > 0x7FF or DLC > 8) */
  MCP2515_ERR_LOOPBACK = -6  /**< Loopback self-test verification failed */
} MCP2515_Status_t;

/** @brief MCP2515 operating modes (CANCTRL.REQOP[2:0] / CANSTAT.OPMOD[2:0]). */
typedef enum {
  MCP2515_MODE_NORMAL      = 0x00U, /**< Active on physical CAN bus */
  MCP2515_MODE_SLEEP       = 0x20U, /**< Low-power sleep mode */
  MCP2515_MODE_LOOPBACK    = 0x40U, /**< Internal loopback (no bus traffic) */
  MCP2515_MODE_LISTEN_ONLY = 0x60U, /**< Silent bus monitor */
  MCP2515_MODE_CONFIG      = 0x80U  /**< Configuration mode */
} MCP2515_Mode_t;

/** @brief Classic CAN 2.0A (11-bit standard ID) frame container. */
typedef struct {
  uint16_t std_id;      /**< 11-bit standard identifier (0x000..0x7FF) */
  uint8_t  dlc;         /**< Payload length in bytes (0..8) */
  uint8_t  data[8];     /**< Frame payload bytes */
} MCP2515_Frame_t;

/** @brief Snapshot of MCP2515 diagnostic & error registers. */
typedef struct {
  uint8_t canstat;      /**< CANSTAT register (current mode in bits [7:5]) */
  uint8_t canintf;      /**< CANINTF interrupt flags */
  uint8_t eflg;         /**< EFLG error/overflow flags */
  uint8_t tec;          /**< Transmit Error Counter */
  uint8_t rec;          /**< Receive Error Counter */
} MCP2515_Diag_t;

/** @brief Hardware binding handle for an MCP2515 instance. */
typedef struct {
  SPI_HandleTypeDef *hspi;       /**< STM32 HAL SPI handle (e.g. &hspi5) */
  GPIO_TypeDef      *cs_port;    /**< Chip Select GPIO port (PD10 -> GPIOD) */
  uint16_t           cs_pin;     /**< Chip Select GPIO pin (GPIO_PIN_10) */
  uint32_t           spi_timeout_ms; /**< SPI blocking timeout [ms] */
} MCP2515_Handle_t;

/* Exported constants (8.000 MHz crystal, 250 kbps, SP = 75%, ICD v5.0 §1.4) -*/
#define MCP2515_8MHZ_250KBPS_CNF1  (0x00U) /**< BRP=0 (TQ=250ns), SJW=1 TQ */
#define MCP2515_8MHZ_250KBPS_CNF2  (0xACU) /**< BTLMODE=1, SAM=0, PS1=6 TQ, Prop=5 TQ */
#define MCP2515_8MHZ_250KBPS_CNF3  (0x03U) /**< PS2=4 TQ (total 16 TQ, SP=12/16=75%) */

/* Exported functions --------------------------------------------------------*/

/**
 * @brief Reset and configure the MCP2515 for 250 kbps (8 MHz crystal, 75% SP).
 * @param dev  Pointer to initialized hardware handle.
 * @param mode Target operating mode after configuration (NORMAL or LOOPBACK).
 * @return MCP2515_OK on success, or negative MCP2515_Status_t error code.
 */
MCP2515_Status_t MCP2515_Init(MCP2515_Handle_t *dev, MCP2515_Mode_t mode);

/**
 * @brief Switch MCP2515 operating mode and verify via CANSTAT.
 * @param dev  Pointer to hardware handle.
 * @param mode Desired MCP2515_Mode_t.
 * @return MCP2515_OK if mode transition confirmed, MCP2515_ERR_MODE otherwise.
 */
MCP2515_Status_t MCP2515_SetMode(MCP2515_Handle_t *dev, MCP2515_Mode_t mode);

/**
 * @brief Transmit a Classic CAN 2.0A frame using the first free TX buffer.
 * @param dev   Pointer to hardware handle.
 * @param frame Frame to transmit (std_id <= 0x7FF, dlc <= 8).
 * @return MCP2515_OK if queued for transmission, error code otherwise.
 */
MCP2515_Status_t MCP2515_SendFrame(MCP2515_Handle_t *dev, const MCP2515_Frame_t *frame);

/**
 * @brief Read one pending CAN frame from RXB0 or RXB1 (auto-clears RXnIF).
 * @param dev   Pointer to hardware handle.
 * @param frame Output buffer for received frame.
 * @return MCP2515_OK if a standard frame was read, MCP2515_ERR_NO_MSG if empty.
 */
MCP2515_Status_t MCP2515_ReadFrame(MCP2515_Handle_t *dev, MCP2515_Frame_t *frame);

/**
 * @brief Read diagnostic registers (CANSTAT, CANINTF, EFLG, TEC, REC).
 * @param dev  Pointer to hardware handle.
 * @param diag Output diagnostic struct.
 * @return MCP2515_OK on success.
 */
MCP2515_Status_t MCP2515_ReadDiag(MCP2515_Handle_t *dev, MCP2515_Diag_t *diag);

/**
 * @brief Clear sticky RX0OVR / RX1OVR overflow bits in EFLG and ERRIF/MERRF.
 * @param dev Pointer to hardware handle.
 * @return MCP2515_OK on success.
 */
MCP2515_Status_t MCP2515_ClearErrors(MCP2515_Handle_t *dev);

/**
 * @brief Run a standalone internal loopback self-test (no CAN bus required).
 *        Verifies SPI5 wiring, MCP2515 8 MHz oscillator, TX/RX frame integrity,
 *        and optionally confirms that the PB1 EXTI interrupt counter increments.
 * @param dev          Pointer to hardware handle.
 * @param exti_counter Optional pointer to volatile EXTI ISR counter (may be NULL).
 * @param exti_ok      Optional output set true if EXTI fired during test (may be NULL).
 * @return MCP2515_OK if frame echoed identically, error code otherwise.
 */
MCP2515_Status_t MCP2515_SelfTestLoopback(MCP2515_Handle_t *dev,
                                          volatile uint32_t *exti_counter,
                                          bool *exti_ok);

#ifdef __cplusplus
}
#endif

#endif /* MCP2515_H */

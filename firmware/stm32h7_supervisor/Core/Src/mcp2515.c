/**
 * @file    mcp2515.c
 * @brief   MCP2515 Classic CAN 2.0A SPI controller driver implementation.
 *          Targets HW-184 (MCP2515 + TJA1050, 8.000 MHz crystal) on SPI5.
 * @author  Team ConFiG
 * @date    2026-12-17
 *
 * @note    Manually written module (not auto-generated).
 *          Callers in FreeRTOS MUST serialize access to the same MCP2515_Handle_t
 *          with a priority-inheritance mutex (ICD v5.0 section 8.2).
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
#include "mcp2515.h"
#include <string.h>

/* Private defines: MCP2515 SPI instruction set ------------------------------*/
#define MCP_CMD_RESET           (0xC0U)
#define MCP_CMD_READ            (0x03U)
#define MCP_CMD_WRITE           (0x02U)
#define MCP_CMD_BIT_MODIFY      (0x05U)
#define MCP_CMD_READ_STATUS     (0xA0U)
#define MCP_CMD_READ_RXB0_SIDH  (0x90U) /**< Read RXB0 starting at SIDH (clears RX0IF) */
#define MCP_CMD_READ_RXB1_SIDH  (0x94U) /**< Read RXB1 starting at SIDH (clears RX1IF) */
#define MCP_CMD_LOAD_TXB0_SIDH  (0x40U)
#define MCP_CMD_LOAD_TXB1_SIDH  (0x42U)
#define MCP_CMD_LOAD_TXB2_SIDH  (0x44U)
#define MCP_CMD_RTS_TXB0        (0x81U)
#define MCP_CMD_RTS_TXB1        (0x82U)
#define MCP_CMD_RTS_TXB2        (0x84U)

/* Private defines: MCP2515 register map -------------------------------------*/
#define MCP_REG_CANSTAT         (0x0EU)
#define MCP_REG_CANCTRL         (0x0FU)
#define MCP_REG_TEC             (0x1CU)
#define MCP_REG_REC             (0x1DU)
#define MCP_REG_CNF3            (0x28U)
#define MCP_REG_CNF2            (0x29U)
#define MCP_REG_CNF1            (0x2AU)
#define MCP_REG_CANINTE         (0x2BU)
#define MCP_REG_CANINTF         (0x2CU)
#define MCP_REG_EFLG            (0x2DU)
#define MCP_REG_TXB0CTRL        (0x30U)
#define MCP_REG_TXB1CTRL        (0x40U)
#define MCP_REG_TXB2CTRL        (0x50U)
#define MCP_REG_RXB0CTRL        (0x60U)
#define MCP_REG_RXB1CTRL        (0x70U)

/* Bitmasks ------------------------------------------------------------------*/
#define MCP_CANCTRL_REQOP_MASK  (0xE0U)
#define MCP_CANSTAT_OPMOD_MASK  (0xE0U)

/* READ_STATUS bit definitions */
#define MCP_STAT_RX0IF          (0x01U)
#define MCP_STAT_RX1IF          (0x02U)
#define MCP_STAT_TX0REQ         (0x04U)
#define MCP_STAT_TX1REQ         (0x10U)
#define MCP_STAT_TX2REQ         (0x40U)

/* RXBnCTRL configuration: RXM=11 (accept all valid frames), BUKT=1 (rollover) */
#define MCP_RXB0CTRL_ALL_BUKT   (0x64U)
#define MCP_RXB1CTRL_ALL        (0x60U)

/* CANINTE: enable RX0 and RX1 interrupts only (avoid error-storm EXTI lockup) */
#define MCP_CANINTE_RX_ONLY     (0x03U)

/* EFLG overflow clear mask (RX0OVR | RX1OVR) */
#define MCP_EFLG_RX_OVR_MASK    (0xC0U)

/* CANINTF error clear mask (MERRF | ERRIF) */
#define MCP_CANINTF_ERR_MASK    (0xA0U)

#define MCP_MODE_TIMEOUT_MS     (50U)

/* Private helpers -----------------------------------------------------------*/

static inline void mcp_cs_low(MCP2515_Handle_t *dev)
{
  HAL_GPIO_WritePin(dev->cs_port, dev->cs_pin, GPIO_PIN_RESET);
}

static inline void mcp_cs_high(MCP2515_Handle_t *dev)
{
  HAL_GPIO_WritePin(dev->cs_port, dev->cs_pin, GPIO_PIN_SET);
}

static MCP2515_Status_t mcp_reset(MCP2515_Handle_t *dev)
{
  uint8_t cmd = MCP_CMD_RESET;
  HAL_StatusTypeDef hal_ret;

  mcp_cs_low(dev);
  hal_ret = HAL_SPI_Transmit(dev->hspi, &cmd, 1U, dev->spi_timeout_ms);
  mcp_cs_high(dev);

  if (hal_ret != HAL_OK)
  {
    return MCP2515_ERR_SPI;
  }

  /* Wait for MCP2515 oscillator start-up timer (128 OSC cycles << 5 ms) */
  HAL_Delay(5U);
  return MCP2515_OK;
}

static MCP2515_Status_t mcp_read_reg(MCP2515_Handle_t *dev, uint8_t reg, uint8_t *val)
{
  uint8_t tx[3] = { MCP_CMD_READ, reg, 0x00U };
  uint8_t rx[3] = { 0U, 0U, 0U };
  HAL_StatusTypeDef hal_ret;

  mcp_cs_low(dev);
  hal_ret = HAL_SPI_TransmitReceive(dev->hspi, tx, rx, 3U, dev->spi_timeout_ms);
  mcp_cs_high(dev);

  if (hal_ret != HAL_OK)
  {
    return MCP2515_ERR_SPI;
  }
  *val = rx[2];
  return MCP2515_OK;
}

static MCP2515_Status_t mcp_write_reg(MCP2515_Handle_t *dev, uint8_t reg, uint8_t val)
{
  uint8_t tx[3] = { MCP_CMD_WRITE, reg, val };
  HAL_StatusTypeDef hal_ret;

  mcp_cs_low(dev);
  hal_ret = HAL_SPI_Transmit(dev->hspi, tx, 3U, dev->spi_timeout_ms);
  mcp_cs_high(dev);

  return (hal_ret == HAL_OK) ? MCP2515_OK : MCP2515_ERR_SPI;
}

static MCP2515_Status_t mcp_bit_modify(MCP2515_Handle_t *dev,
                                       uint8_t reg,
                                       uint8_t mask,
                                       uint8_t data)
{
  uint8_t tx[4] = { MCP_CMD_BIT_MODIFY, reg, mask, data };
  HAL_StatusTypeDef hal_ret;

  mcp_cs_low(dev);
  hal_ret = HAL_SPI_Transmit(dev->hspi, tx, 4U, dev->spi_timeout_ms);
  mcp_cs_high(dev);

  return (hal_ret == HAL_OK) ? MCP2515_OK : MCP2515_ERR_SPI;
}

static MCP2515_Status_t mcp_read_status(MCP2515_Handle_t *dev, uint8_t *status)
{
  uint8_t tx[2] = { MCP_CMD_READ_STATUS, 0x00U };
  uint8_t rx[2] = { 0U, 0U };
  HAL_StatusTypeDef hal_ret;

  mcp_cs_low(dev);
  hal_ret = HAL_SPI_TransmitReceive(dev->hspi, tx, rx, 2U, dev->spi_timeout_ms);
  mcp_cs_high(dev);

  if (hal_ret != HAL_OK)
  {
    return MCP2515_ERR_SPI;
  }
  *status = rx[1];
  return MCP2515_OK;
}

static MCP2515_Status_t mcp_read_rx_buffer(MCP2515_Handle_t *dev,
                                           uint8_t read_cmd,
                                           MCP2515_Frame_t *frame,
                                           bool *is_extended)
{
  /* 1 command byte + 5 header bytes (SIDH, SIDL, EID8, EID0, DLC) + 8 data bytes */
  uint8_t tx[14];
  uint8_t rx[14];
  HAL_StatusTypeDef hal_ret;
  uint8_t dlc;

  memset(tx, 0, sizeof(tx));
  tx[0] = read_cmd;

  mcp_cs_low(dev);
  hal_ret = HAL_SPI_TransmitReceive(dev->hspi, tx, rx, 14U, dev->spi_timeout_ms);
  mcp_cs_high(dev);

  if (hal_ret != HAL_OK)
  {
    return MCP2515_ERR_SPI;
  }

  *is_extended = ((rx[2] & 0x08U) != 0U);
  frame->std_id = (uint16_t)(((uint16_t)rx[1] << 3) | ((uint16_t)rx[2] >> 5));
  dlc = (uint8_t)(rx[5] & 0x0FU);
  if (dlc > 8U)
  {
    dlc = 8U;
  }
  frame->dlc = dlc;
  memset(frame->data, 0, sizeof(frame->data));
  memcpy(frame->data, &rx[6], dlc);

  return MCP2515_OK;
}

/* Public functions ----------------------------------------------------------*/

MCP2515_Status_t MCP2515_SetMode(MCP2515_Handle_t *dev, MCP2515_Mode_t mode)
{
  MCP2515_Status_t ret;
  uint8_t canstat = 0U;
  uint32_t t_start;

  if ((dev == NULL) || (dev->hspi == NULL))
  {
    return MCP2515_ERR_PARAM;
  }

  ret = mcp_bit_modify(dev, MCP_REG_CANCTRL, MCP_CANCTRL_REQOP_MASK, (uint8_t)mode);
  if (ret != MCP2515_OK)
  {
    return ret;
  }

  t_start = HAL_GetTick();
  while ((HAL_GetTick() - t_start) < MCP_MODE_TIMEOUT_MS)
  {
    ret = mcp_read_reg(dev, MCP_REG_CANSTAT, &canstat);
    if (ret != MCP2515_OK)
    {
      return ret;
    }
    if ((canstat & MCP_CANSTAT_OPMOD_MASK) == (uint8_t)mode)
    {
      return MCP2515_OK;
    }
    HAL_Delay(1U);
  }

  return MCP2515_ERR_MODE;
}

MCP2515_Status_t MCP2515_Init(MCP2515_Handle_t *dev, MCP2515_Mode_t mode)
{
  MCP2515_Status_t ret;
  uint8_t canstat = 0U;

  if ((dev == NULL) || (dev->hspi == NULL))
  {
    return MCP2515_ERR_PARAM;
  }

  if (dev->spi_timeout_ms == 0U)
  {
    dev->spi_timeout_ms = 20U;
  }

  mcp_cs_high(dev);

  /* 1. Software Reset -> enters Configuration Mode (OPMOD = 0x80) */
  ret = mcp_reset(dev);
  if (ret != MCP2515_OK)
  {
    return ret;
  }

  ret = mcp_read_reg(dev, MCP_REG_CANSTAT, &canstat);
  if (ret != MCP2515_OK)
  {
    return ret;
  }
  if ((canstat & MCP_CANSTAT_OPMOD_MASK) != (uint8_t)MCP2515_MODE_CONFIG)
  {
    /* Likely SPI5 wiring / MISO divider / VCC problem */
    return MCP2515_ERR_MODE;
  }

  /* 2. Bit timing: 8.000 MHz crystal -> 250 kbps, 16 TQ/bit, SP = 75.0%, SJW = 1 */
  if ((mcp_write_reg(dev, MCP_REG_CNF1, MCP2515_8MHZ_250KBPS_CNF1) != MCP2515_OK) ||
      (mcp_write_reg(dev, MCP_REG_CNF2, MCP2515_8MHZ_250KBPS_CNF2) != MCP2515_OK) ||
      (mcp_write_reg(dev, MCP_REG_CNF3, MCP2515_8MHZ_250KBPS_CNF3) != MCP2515_OK))
  {
    return MCP2515_ERR_SPI;
  }

  /* 3. Receive buffers: accept all valid frames + enable RXB0 -> RXB1 rollover */
  if ((mcp_write_reg(dev, MCP_REG_RXB0CTRL, MCP_RXB0CTRL_ALL_BUKT) != MCP2515_OK) ||
      (mcp_write_reg(dev, MCP_REG_RXB1CTRL, MCP_RXB1CTRL_ALL)      != MCP2515_OK))
  {
    return MCP2515_ERR_SPI;
  }

  /* 4. Clear pending flags and enable RX0/RX1 interrupts on INT pin */
  if ((mcp_write_reg(dev, MCP_REG_CANINTF, 0x00U)              != MCP2515_OK) ||
      (mcp_write_reg(dev, MCP_REG_EFLG,    0x00U)              != MCP2515_OK) ||
      (mcp_write_reg(dev, MCP_REG_CANINTE, MCP_CANINTE_RX_ONLY)!= MCP2515_OK))
  {
    return MCP2515_ERR_SPI;
  }

  /* 5. Transition to target operating mode and verify */
  return MCP2515_SetMode(dev, mode);
}

MCP2515_Status_t MCP2515_SendFrame(MCP2515_Handle_t *dev, const MCP2515_Frame_t *frame)
{
  uint8_t status = 0U;
  uint8_t load_cmd;
  uint8_t rts_cmd;
  uint8_t tx[14];
  HAL_StatusTypeDef hal_ret;
  MCP2515_Status_t ret;

  if ((dev == NULL) || (frame == NULL) || (frame->std_id > 0x7FFU) || (frame->dlc > 8U))
  {
    return MCP2515_ERR_PARAM;
  }

  ret = mcp_read_status(dev, &status);
  if (ret != MCP2515_OK)
  {
    return ret;
  }

  /* Select first free TX buffer */
  if ((status & MCP_STAT_TX0REQ) == 0U)
  {
    load_cmd = MCP_CMD_LOAD_TXB0_SIDH;
    rts_cmd  = MCP_CMD_RTS_TXB0;
  }
  else if ((status & MCP_STAT_TX1REQ) == 0U)
  {
    load_cmd = MCP_CMD_LOAD_TXB1_SIDH;
    rts_cmd  = MCP_CMD_RTS_TXB1;
  }
  else if ((status & MCP_STAT_TX2REQ) == 0U)
  {
    load_cmd = MCP_CMD_LOAD_TXB2_SIDH;
    rts_cmd  = MCP_CMD_RTS_TXB2;
  }
  else
  {
    return MCP2515_ERR_TX_BUSY;
  }

  tx[0] = load_cmd;
  tx[1] = (uint8_t)(frame->std_id >> 3);         /* SIDH */
  tx[2] = (uint8_t)((frame->std_id & 0x07U) << 5);/* SIDL (EXIDE = 0) */
  tx[3] = 0x00U;                                 /* EID8 */
  tx[4] = 0x00U;                                 /* EID0 */
  tx[5] = (uint8_t)(frame->dlc & 0x0FU);         /* DLC (RTR = 0) */
  memcpy(&tx[6], frame->data, frame->dlc);

  mcp_cs_low(dev);
  hal_ret = HAL_SPI_Transmit(dev->hspi, tx, (uint16_t)(6U + frame->dlc), dev->spi_timeout_ms);
  mcp_cs_high(dev);
  if (hal_ret != HAL_OK)
  {
    return MCP2515_ERR_SPI;
  }

  /* Request-To-Send */
  mcp_cs_low(dev);
  hal_ret = HAL_SPI_Transmit(dev->hspi, &rts_cmd, 1U, dev->spi_timeout_ms);
  mcp_cs_high(dev);

  return (hal_ret == HAL_OK) ? MCP2515_OK : MCP2515_ERR_SPI;
}

MCP2515_Status_t MCP2515_ReadFrame(MCP2515_Handle_t *dev, MCP2515_Frame_t *frame)
{
  uint8_t status = 0U;
  bool is_ext = false;
  MCP2515_Status_t ret;

  if ((dev == NULL) || (frame == NULL))
  {
    return MCP2515_ERR_PARAM;
  }

  ret = mcp_read_status(dev, &status);
  if (ret != MCP2515_OK)
  {
    return ret;
  }

  /* Check RXB0 first, then RXB1 */
  if ((status & MCP_STAT_RX0IF) != 0U)
  {
    ret = mcp_read_rx_buffer(dev, MCP_CMD_READ_RXB0_SIDH, frame, &is_ext);
    if (ret != MCP2515_OK)
    {
      return ret;
    }
    if (!is_ext)
    {
      return MCP2515_OK;
    }
  }

  if ((status & MCP_STAT_RX1IF) != 0U)
  {
    ret = mcp_read_rx_buffer(dev, MCP_CMD_READ_RXB1_SIDH, frame, &is_ext);
    if (ret != MCP2515_OK)
    {
      return ret;
    }
    if (!is_ext)
    {
      return MCP2515_OK;
    }
  }

  return MCP2515_ERR_NO_MSG;
}

MCP2515_Status_t MCP2515_ReadDiag(MCP2515_Handle_t *dev, MCP2515_Diag_t *diag)
{
  if ((dev == NULL) || (diag == NULL))
  {
    return MCP2515_ERR_PARAM;
  }

  if ((mcp_read_reg(dev, MCP_REG_CANSTAT, &diag->canstat) != MCP2515_OK) ||
      (mcp_read_reg(dev, MCP_REG_CANINTF, &diag->canintf) != MCP2515_OK) ||
      (mcp_read_reg(dev, MCP_REG_EFLG,    &diag->eflg)    != MCP2515_OK) ||
      (mcp_read_reg(dev, MCP_REG_TEC,     &diag->tec)     != MCP2515_OK) ||
      (mcp_read_reg(dev, MCP_REG_REC,     &diag->rec)     != MCP2515_OK))
  {
    return MCP2515_ERR_SPI;
  }

  return MCP2515_OK;
}

MCP2515_Status_t MCP2515_ClearErrors(MCP2515_Handle_t *dev)
{
  if (dev == NULL)
  {
    return MCP2515_ERR_PARAM;
  }

  if ((mcp_bit_modify(dev, MCP_REG_EFLG,    MCP_EFLG_RX_OVR_MASK, 0x00U) != MCP2515_OK) ||
      (mcp_bit_modify(dev, MCP_REG_CANINTF, MCP_CANINTF_ERR_MASK, 0x00U) != MCP2515_OK))
  {
    return MCP2515_ERR_SPI;
  }

  return MCP2515_OK;
}

MCP2515_Status_t MCP2515_SelfTestLoopback(MCP2515_Handle_t *dev,
                                          volatile uint32_t *exti_counter,
                                          bool *exti_ok)
{
  MCP2515_Status_t ret;
  MCP2515_Frame_t tx_frame = {
    .std_id = 0x519U,
    .dlc    = 6U,
    .data   = { 0x48U, 0x37U, 0xA5U, 0x5AU, 0x01U, 0xFEU, 0x00U, 0x00U }
  };
  MCP2515_Frame_t rx_frame;
  uint32_t exti_before = (exti_counter != NULL) ? *exti_counter : 0U;
  uint32_t t_start;

  if (exti_ok != NULL)
  {
    *exti_ok = false;
  }

  /* Configure fresh in internal LOOPBACK mode */
  ret = MCP2515_Init(dev, MCP2515_MODE_LOOPBACK);
  if (ret != MCP2515_OK)
  {
    return ret;
  }

  ret = MCP2515_SendFrame(dev, &tx_frame);
  if (ret != MCP2515_OK)
  {
    return ret;
  }

  /* Poll up to 50 ms for looped-back frame */
  t_start = HAL_GetTick();
  ret = MCP2515_ERR_NO_MSG;
  while ((HAL_GetTick() - t_start) < 50U)
  {
    ret = MCP2515_ReadFrame(dev, &rx_frame);
    if (ret == MCP2515_OK)
    {
      break;
    }
    HAL_Delay(1U);
  }

  if (ret != MCP2515_OK)
  {
    return MCP2515_ERR_LOOPBACK;
  }

  if ((rx_frame.std_id != tx_frame.std_id) ||
      (rx_frame.dlc    != tx_frame.dlc)    ||
      (memcmp(rx_frame.data, tx_frame.data, tx_frame.dlc) != 0))
  {
    return MCP2515_ERR_LOOPBACK;
  }

  if ((exti_counter != NULL) && (exti_ok != NULL))
  {
    *exti_ok = (*exti_counter > exti_before);
  }

  return MCP2515_OK;
}

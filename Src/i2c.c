/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    i2c.c
  * @brief   Configuração de barramento I2C Open-Drain por software (100 kHz)
  *          nos pinos PB15 (SCL) e PB7 (SDA) para controle do TVP5150,
  *          liberando PB6 para DCMI_D5 e PD3 para LTDC_G7 (VGA Green MSB).
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "i2c.h"

/* USER CODE BEGIN 0 */
#define SOFT_I2C_PORT       GPIOB
#define SOFT_I2C_SCL_PIN    GPIO_PIN_15
#define SOFT_I2C_SDA_PIN    GPIO_PIN_7

static void SoftI2C_DelayHalfBit(void)
{
  /* 5.0 us exatos independentemente de SYSCLK (240/400/480 MHz) -> 100 kHz Standard-Mode I2C */
  uint32_t cycles = SystemCoreClock / 200000UL;
  if ((DWT->CTRL & DWT_CTRL_CYCCNTENA_Msk) != 0U)
  {
    uint32_t start = DWT->CYCCNT;
    while ((uint32_t)(DWT->CYCCNT - start) < cycles)
    {
      __NOP();
    }
  }
  else
  {
    uint32_t loops = cycles / 3UL;
    for (volatile uint32_t d = 0; d < loops; d++)
    {
      __NOP();
    }
  }
}

static inline void SoftI2C_SCL_High(void)
{
  SOFT_I2C_PORT->BSRR = SOFT_I2C_SCL_PIN;
  /* Suporte a clock stretching pelo escravo I2C (~250 us timeout @ 480 MHz) */
  uint32_t guard = 120000UL;
  while (((SOFT_I2C_PORT->IDR & SOFT_I2C_SCL_PIN) == 0U) && (guard-- > 0U))
  {
    __NOP();
  }
}

static inline void SoftI2C_SCL_Low(void)
{
  SOFT_I2C_PORT->BSRR = ((uint32_t)SOFT_I2C_SCL_PIN << 16U);
}

static inline void SoftI2C_SDA_High(void)
{
  SOFT_I2C_PORT->BSRR = SOFT_I2C_SDA_PIN;
}

static inline void SoftI2C_SDA_Low(void)
{
  SOFT_I2C_PORT->BSRR = ((uint32_t)SOFT_I2C_SDA_PIN << 16U);
}

static inline uint8_t SoftI2C_SDA_Read(void)
{
  return ((SOFT_I2C_PORT->IDR & SOFT_I2C_SDA_PIN) != 0U) ? 1U : 0U;
}

static void SoftI2C_Start(void)
{
  SoftI2C_SDA_High();
  SoftI2C_DelayHalfBit();
  SoftI2C_SCL_High();
  SoftI2C_DelayHalfBit();
  SoftI2C_SDA_Low();
  SoftI2C_DelayHalfBit();
  SoftI2C_SCL_Low();
  SoftI2C_DelayHalfBit();
}

static void SoftI2C_Stop(void)
{
  SoftI2C_SCL_Low();
  SoftI2C_SDA_Low();
  SoftI2C_DelayHalfBit();
  SoftI2C_SCL_High();
  SoftI2C_DelayHalfBit();
  SoftI2C_SDA_High();
  SoftI2C_DelayHalfBit();
}

/* Retorna 0 em caso de ACK (SDA puxado para 0 pelo TVP5150), 1 em caso de NACK */
static uint8_t SoftI2C_WriteByte(uint8_t byte)
{
  for (uint8_t bit = 0; bit < 8U; bit++)
  {
    if ((byte & 0x80U) != 0U)
    {
      SoftI2C_SDA_High();
    }
    else
    {
      SoftI2C_SDA_Low();
    }
    byte <<= 1U;
    SoftI2C_DelayHalfBit();
    SoftI2C_SCL_High();
    SoftI2C_DelayHalfBit();
    SoftI2C_SCL_Low();
  }

  /* Pulso de leitura do ACK */
  SoftI2C_SDA_High();
  SoftI2C_DelayHalfBit();
  SoftI2C_SCL_High();
  SoftI2C_DelayHalfBit();
  uint8_t nack = SoftI2C_SDA_Read();
  SoftI2C_SCL_Low();
  SoftI2C_DelayHalfBit();
  return nack;
}

static uint8_t SoftI2C_ReadByte(uint8_t send_ack)
{
  uint8_t val = 0U;
  SoftI2C_SDA_High();

  for (uint8_t bit = 0; bit < 8U; bit++)
  {
    val <<= 1U;
    SoftI2C_DelayHalfBit();
    SoftI2C_SCL_High();
    SoftI2C_DelayHalfBit();
    if (SoftI2C_SDA_Read() != 0U)
    {
      val |= 0x01U;
    }
    SoftI2C_SCL_Low();
  }

  /* Envia ACK (0) ou NACK (1) ao escravo */
  if (send_ack != 0U)
  {
    SoftI2C_SDA_Low();
  }
  else
  {
    SoftI2C_SDA_High();
  }
  SoftI2C_DelayHalfBit();
  SoftI2C_SCL_High();
  SoftI2C_DelayHalfBit();
  SoftI2C_SCL_Low();
  SoftI2C_SDA_High();
  SoftI2C_DelayHalfBit();
  return val;
}
/* USER CODE END 0 */

I2C_HandleTypeDef hi2c1;

/* I2C1 init function */
void MX_I2C1_Init(void)
{
  /* USER CODE BEGIN I2C1_Init 0 */
  GPIO_InitTypeDef GPIO_InitStruct = {0};

  /* Habilita contador de ciclos DWT para temporização exata de 100 kHz em qualquer SYSCLK */
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

  __HAL_RCC_GPIOB_CLK_ENABLE();

  /* Configura PB15 (SCL) e PB7 (SDA) em Open-Drain com Pull-Up interno */
  HAL_GPIO_WritePin(SOFT_I2C_PORT, SOFT_I2C_SCL_PIN | SOFT_I2C_SDA_PIN, GPIO_PIN_SET);
  GPIO_InitStruct.Pin = SOFT_I2C_SCL_PIN | SOFT_I2C_SDA_PIN;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_OD;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(SOFT_I2C_PORT, &GPIO_InitStruct);

  /* Recuperação de barramento I2C (9 pulsos de clock + STOP caso o escravo esteja preso) */
  SoftI2C_SDA_High();
  for (uint8_t i = 0; i < 9U; i++)
  {
    if (SoftI2C_SDA_Read() != 0U)
    {
      break;
    }
    SoftI2C_SCL_Low();
    SoftI2C_DelayHalfBit();
    SoftI2C_SCL_High();
    SoftI2C_DelayHalfBit();
  }
  SoftI2C_Stop();
  return;
  /* USER CODE END I2C1_Init 0 */
}

void HAL_I2C_MspInit(I2C_HandleTypeDef* i2cHandle)
{
  UNUSED(i2cHandle);
}

void HAL_I2C_MspDeInit(I2C_HandleTypeDef* i2cHandle)
{
  UNUSED(i2cHandle);
}

/* USER CODE BEGIN 1 */
HAL_StatusTypeDef SoftI2C_IsDeviceReady(uint16_t DevAddress, uint32_t Trials)
{
  if (Trials == 0U)
  {
    Trials = 1U;
  }

  for (uint32_t t = 0; t < Trials; t++)
  {
    SoftI2C_Start();
    uint8_t nack = SoftI2C_WriteByte((uint8_t)(DevAddress & 0xFEU));
    SoftI2C_Stop();
    if (nack == 0U)
    {
      return HAL_OK;
    }
    SoftI2C_DelayHalfBit();
  }
  return HAL_ERROR;
}

HAL_StatusTypeDef SoftI2C_Mem_Write8(uint16_t DevAddress, uint8_t MemAddress, uint8_t Value)
{
  SoftI2C_Start();
  if (SoftI2C_WriteByte((uint8_t)(DevAddress & 0xFEU)) != 0U)
  {
    SoftI2C_Stop();
    return HAL_ERROR;
  }
  if (SoftI2C_WriteByte(MemAddress) != 0U)
  {
    SoftI2C_Stop();
    return HAL_ERROR;
  }
  if (SoftI2C_WriteByte(Value) != 0U)
  {
    SoftI2C_Stop();
    return HAL_ERROR;
  }
  SoftI2C_Stop();
  return HAL_OK;
}

HAL_StatusTypeDef SoftI2C_Mem_Read8(uint16_t DevAddress, uint8_t MemAddress, uint8_t *pValue)
{
  if (pValue == NULL)
  {
    return HAL_ERROR;
  }

  SoftI2C_Start();
  if (SoftI2C_WriteByte((uint8_t)(DevAddress & 0xFEU)) != 0U)
  {
    SoftI2C_Stop();
    return HAL_ERROR;
  }
  if (SoftI2C_WriteByte(MemAddress) != 0U)
  {
    SoftI2C_Stop();
    return HAL_ERROR;
  }

  /* Repeated START para leitura do registrador selecionado no TVP5150 */
  SoftI2C_Start();
  if (SoftI2C_WriteByte((uint8_t)(DevAddress | 0x01U)) != 0U)
  {
    SoftI2C_Stop();
    return HAL_ERROR;
  }
  *pValue = SoftI2C_ReadByte(0U); /* NACK no último byte */
  SoftI2C_Stop();
  return HAL_OK;
}
/* USER CODE END 1 */

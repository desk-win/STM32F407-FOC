/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    usart.c
  * @brief   This file provides code for the configuration
  *          of the USART instances.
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
#include "usart.h"

/* USER CODE BEGIN 0 */
#include <stdio.h>
#include <stdarg.h>
#define UART_PRINTF_BUFFER_SIZE 128U
#define UART_PRINTF_TIMEOUT_MS  1000U
/* USER CODE END 0 */

UART_HandleTypeDef huart3;

/* USART3 init function */

void MX_USART3_UART_Init(void)
{

  /* USER CODE BEGIN USART3_Init 0 */

  /* USER CODE END USART3_Init 0 */

  /* USER CODE BEGIN USART3_Init 1 */

  /* USER CODE END USART3_Init 1 */
  huart3.Instance = USART3;
  huart3.Init.BaudRate = 115200;
  huart3.Init.WordLength = UART_WORDLENGTH_8B;
  huart3.Init.StopBits = UART_STOPBITS_1;
  huart3.Init.Parity = UART_PARITY_NONE;
  huart3.Init.Mode = UART_MODE_TX_RX;
  huart3.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart3.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart3) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART3_Init 2 */

  /* USER CODE END USART3_Init 2 */

}

void HAL_UART_MspInit(UART_HandleTypeDef* uartHandle)
{

  GPIO_InitTypeDef GPIO_InitStruct = {0};
  if(uartHandle->Instance==USART3)
  {
  /* USER CODE BEGIN USART3_MspInit 0 */

  /* USER CODE END USART3_MspInit 0 */
    /* USART3 clock enable */
    __HAL_RCC_USART3_CLK_ENABLE();

    __HAL_RCC_GPIOD_CLK_ENABLE();
    /**USART3 GPIO Configuration
    PD8     ------> USART3_TX
    PD9     ------> USART3_RX
    */
    GPIO_InitStruct.Pin = GPIO_PIN_8|GPIO_PIN_9;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    GPIO_InitStruct.Alternate = GPIO_AF7_USART3;
    HAL_GPIO_Init(GPIOD, &GPIO_InitStruct);

  /* USER CODE BEGIN USART3_MspInit 1 */

  /* USER CODE END USART3_MspInit 1 */
  }
}

void HAL_UART_MspDeInit(UART_HandleTypeDef* uartHandle)
{

  if(uartHandle->Instance==USART3)
  {
  /* USER CODE BEGIN USART3_MspDeInit 0 */

  /* USER CODE END USART3_MspDeInit 0 */
    /* Peripheral clock disable */
    __HAL_RCC_USART3_CLK_DISABLE();

    /**USART3 GPIO Configuration
    PD8     ------> USART3_TX
    PD9     ------> USART3_RX
    */
    HAL_GPIO_DeInit(GPIOD, GPIO_PIN_8|GPIO_PIN_9);

  /* USER CODE BEGIN USART3_MspDeInit 1 */

  /* USER CODE END USART3_MspDeInit 1 */
  }
}

/* USER CODE BEGIN 1 */

int uart_printf(const char *format, ...)
{
  char buffer[UART_PRINTF_BUFFER_SIZE];
  va_list args;
  int length;

  if(format==NULL)return -1;

  va_start(args,format);
  length=vsnprintf(buffer,sizeof(buffer),format,args);
  va_end(args);

  if(length<0)return -1;
  if((uint32_t)length>=sizeof(buffer))length=(int)sizeof(buffer)-1;
  if(length>0)
  {
    if(HAL_UART_Transmit(&huart3,(uint8_t *)buffer,(uint16_t)length,UART_PRINTF_TIMEOUT_MS)!=HAL_OK)
    {
      return -1;
    }
  }
  return length;
}

/* 使用递增索引区分空和满，环形缓冲区可完整容纳 512 个 float。 */
#define USART_FLOAT_RING_SIZE  512U
#define USART_FLOAT_RING_MASK  (USART_FLOAT_RING_SIZE - 1U)

static volatile float usart_float_ring[USART_FLOAT_RING_SIZE];
static volatile uint32_t usart_float_ring_write;
static volatile uint32_t usart_float_ring_read;

/* 写入一个 float；缓冲区满时返回 0。单生产者、单消费者调用。 */
uint8_t Usart_RingWriteFloat(float value)
{
  uint32_t write = usart_float_ring_write;

  if ((uint32_t)(write - usart_float_ring_read) >= USART_FLOAT_RING_SIZE)
  {
    return 0U;
  }

  usart_float_ring[write & USART_FLOAT_RING_MASK] = value;
  __DMB();
  usart_float_ring_write = write + 1U;
  return 1U;
}

/* 读取一个 float；没有数据时返回 0。 */
uint8_t Usart_RingReadFloat(float *value)
{
  uint32_t read = usart_float_ring_read;

  if ((value == NULL) || (read == usart_float_ring_write))
  {
    return 0U;
  }

  *value = usart_float_ring[read & USART_FLOAT_RING_MASK];
  __DMB();
  usart_float_ring_read = read + 1U;
  return 1U;
}

/* 返回当前可读取的 float 数量。 */
uint16_t Usart_RingCount(void)
{
  return (uint16_t)(usart_float_ring_write - usart_float_ring_read);
}

/* 最多打印 count 个已有数据，每个 float 单独一行。 */
void Usart_RingPrintFloats(uint16_t count)
{
  float value;

  while ((count-- > 0U) && Usart_RingReadFloat(&value))
  {
    uart_printf("%f\r\n", value);
  }
}

/* USER CODE END 1 */


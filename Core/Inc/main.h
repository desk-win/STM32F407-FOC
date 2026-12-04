/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.h
  * @brief          : Header for main.c file.
  *                   This file contains the common defines of the application.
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

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __MAIN_H
#define __MAIN_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "stm32f4xx_hal.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Exported types ------------------------------------------------------------*/
/* USER CODE BEGIN ET */

/* USER CODE END ET */

/* Exported constants --------------------------------------------------------*/
/* USER CODE BEGIN EC */

/* USER CODE END EC */

/* Exported macro ------------------------------------------------------------*/
/* USER CODE BEGIN EM */

/* USER CODE END EM */

/* Exported functions prototypes ---------------------------------------------*/
void Error_Handler(void);

/* USER CODE BEGIN EFP */

/* USER CODE END EFP */

/* Private defines -----------------------------------------------------------*/
#define MOTOR_CS_Pin GPIO_PIN_13
#define MOTOR_CS_GPIO_Port GPIOC
#define DRIVER_TEMP_Pin GPIO_PIN_0
#define DRIVER_TEMP_GPIO_Port GPIOC
#define PVDDSENSE_Pin GPIO_PIN_1
#define PVDDSENSE_GPIO_Port GPIOC
#define ASENSE_Pin GPIO_PIN_2
#define ASENSE_GPIO_Port GPIOC
#define BSENSE_Pin GPIO_PIN_3
#define BSENSE_GPIO_Port GPIOC
#define TFT_CS_Pin GPIO_PIN_4
#define TFT_CS_GPIO_Port GPIOA
#define CSENSE_Pin GPIO_PIN_4
#define CSENSE_GPIO_Port GPIOC
#define LED_Pin GPIO_PIN_10
#define LED_GPIO_Port GPIOE
#define MOTOR_GATE_Pin GPIO_PIN_12
#define MOTOR_GATE_GPIO_Port GPIOB
#define TFT_DC_Pin GPIO_PIN_6
#define TFT_DC_GPIO_Port GPIOC
#define TFT_RES_Pin GPIO_PIN_7
#define TFT_RES_GPIO_Port GPIOC
#define TFT_BLK_Pin GPIO_PIN_8
#define TFT_BLK_GPIO_Port GPIOC
#define Flash_CS_Pin GPIO_PIN_15
#define Flash_CS_GPIO_Port GPIOA
#define MOTOR_NFAULT_Pin GPIO_PIN_2
#define MOTOR_NFAULT_GPIO_Port GPIOD
#define Encoder_A_Pin GPIO_PIN_3
#define Encoder_A_GPIO_Port GPIOD
#define Encoder_A_EXTI_IRQn EXTI3_IRQn
#define Encoder_B_Pin GPIO_PIN_4
#define Encoder_B_GPIO_Port GPIOD
#define Encoder_SW_Pin GPIO_PIN_5
#define Encoder_SW_GPIO_Port GPIOD

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */

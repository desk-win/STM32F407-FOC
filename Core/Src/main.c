/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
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
#include "main.h"
#include "adc.h"
#include "can.h"
#include "i2c.h"
#include "spi.h"
#include "stm32f4xx_hal.h"
#include "stm32f4xx_hal_gpio.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "tft.h"
#include "as5600.h"
#include "encoder.h"
#include "drv8301.h"
#include "current.h"
#include "foc.h"
#include "dwt.h"
#include "adc2_monitor.h"
#include <stdint.h>
#include "led.h"
#include "foc_smo.h"
#include "foc_ekf.h"
#include <math.h>
#include "mtpa_v.h"
#include "angle_correct.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define MANUAL_CURRENT_TEST  1
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_ADC1_Init();
  MX_ADC2_Init();
  MX_CAN1_Init();
  MX_I2C1_Init();
  MX_SPI1_Init();
  MX_SPI3_Init();
  MX_TIM1_Init();
  MX_USART3_UART_Init();
  MX_TIM2_Init();
  /* USER CODE BEGIN 2 */
  MTPA_Init();
  uint32_t last_monitor_tick = 0U;
  float initial_bus_voltage = 12.0f;

  if (Current_Init() != HAL_OK) {
    uart_printf("current init fail\r\n");
  }else {
    uart_printf("current init success\r\n");
  }
  if (AS5600_Init() != HAL_OK) {
    uart_printf("as5600 init fail\r\n");
  }else {
    uart_printf("as5600 init success\r\n");
  }
  TFT_Init();
  Encoder_Init();
  DRV_8301_Init();
  DWT_Init();
  if (ADC2_MonitorRead(&monitor_data) == HAL_OK) {
    initial_bus_voltage = monitor_data.bus_voltage;
    ADC2_MonitorDisplay(&monitor_data);
  } else {
    uart_printf("adc2 monitor read fail, use 12.0V\r\n");
  }
  /* 启动 PWM、初始化电流 PI，并自动完成一次电角度对齐 */
  FOC_Init(initial_bus_voltage);
  HAL_TIM_Base_Start_IT(&htim2);
  // 无感SMO
  Smo_Init(&test_smo);
  // 无感EKF
  EKF_Init(&test_ekf);
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  int32_t temp_count = 0, last_temp_count = 0;
  
  // Calib_Start();
  // while (cal_state != CAL_DONE) { }          // 约 6 s
  // int valid = (cal_r_f > 0.95f) && (cal_r_r > 0.95f) &&
  //           (fabsf(cal_gamma) < 1.2f);          // 滞后角 < 约 70°,否则怀疑没锁住
  // uart_printf(valid ? "OK " : "INVALID ");
  // uart_printf("f=%.2f r=%.3f | r=%.2f r=%.3f | gamma=%.2f delta=%.2f | new_offset=%.4f\r\n",
  //             cal_err_f * 57.2958f, cal_r_f,
  //             cal_err_r * 57.2958f, cal_r_r,
  //             cal_gamma * 57.2958f, cal_delta * 57.2958f, cal_result);
  // cal_state = CAL_OFF;
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    Encoder_Update();
    temp_count = Encoder_GetCount();
    if (temp_count > last_temp_count) {
      speed_ki += 0.01f;
      last_temp_count = temp_count;
    }else if (temp_count < last_temp_count) {
      speed_ki -= 0.01f;
      last_temp_count = temp_count;
    }
    if ((HAL_GetTick() - last_monitor_tick) >= 250U) {
      last_monitor_tick = HAL_GetTick();
      if (ADC2_MonitorRead(&monitor_data) == HAL_OK) {
        FOC_SetBusVoltage(monitor_data.bus_voltage);
        ADC2_MonitorDisplay(&monitor_data);
      }
    }
    if (HAL_GPIO_ReadPin(Encoder_SW_GPIO_Port, Encoder_SW_Pin) == GPIO_PIN_RESET) {
      while(HAL_GPIO_ReadPin(Encoder_SW_GPIO_Port, Encoder_SW_Pin) == GPIO_PIN_RESET);
      if (printf_idq == 0) {
        
        printf_idq = 1;
      }else {
        
        printf_idq = 0;
      }
    }
    if (printf_idq_done) {
      for (uint16_t i = 0; i<2048; i++) {
        uart_printf("%f, %f, %f, %f, %f\r\n",logiqbuf[i][0], logiqbuf[i][1], logiqbuf[i][2],
                    logiqbuf[i][3], logiqbuf[i][4]);
        // uart_printf("%f\r\n",logiqbuf[i][0]);
      }
      printf_idq_done = 0;
    }
    TFT_ShowFloatNum(80U, 48U, speed_ki, 1, 3, BLACK, WHITE, 16);
    // uart_printf("%f\r\n",loop_speed);
    HAL_Delay(1);
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 4;
  RCC_OscInitStruct.PLL.PLLN = 168;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 4;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */

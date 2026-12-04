#include "led.h"
#include "main.h"
#include "stm32f4xx_hal.h"
#include "stm32f4xx_hal_gpio.h"
#include <stdint.h>



void Led_ON(void){
    HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin, GPIO_PIN_SET);
}

void Led_OFF(void){
    HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin, GPIO_PIN_RESET);
}

void Led_Twink(uint32_t gap_ms){
    Led_ON();
    HAL_Delay(gap_ms);
    Led_OFF();
    HAL_Delay(gap_ms);
}


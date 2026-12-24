#include "drv8301.h"
#include "main.h"
#include "spi.h"
#include "stm32f4xx_hal.h"
#include "stm32f4xx_hal_gpio.h"
#include "stm32f4xx_hal_spi.h"
#include "stm32f4xx_hal_tim.h"
#include "tim.h"
#include "usart.h"
#include <stdint.h>
#include "current.h"

#define CONTROL_REGISTER2_DATA   0x0191
#define CONTROL_REGISTER3_DATA   0x0000


/**
*   @brief 使能时要确保电机的相电压没有被抬高
*
*/
void DRV8301_ENGATE(void){
    HAL_GPIO_WritePin(MOTOR_GATE_GPIO_Port, MOTOR_GATE_Pin, GPIO_PIN_RESET);
    HAL_Delay(10);
    HAL_GPIO_WritePin(MOTOR_GATE_GPIO_Port, MOTOR_GATE_Pin, GPIO_PIN_SET);
    HAL_Delay(20);
}

/**
*   @brief DRV8301读写数据
*
*/
uint16_t DRV_8301_ReadWrite(uint16_t t_data){
    uint8_t tx[2] = {
        (uint8_t)(t_data >> 8),
        (uint8_t)(t_data & 0xFF)
    };
    uint8_t rx[2] = {0};
    uint16_t r_data = 0;
    DRV_CS_SELECT();
    if (HAL_SPI_TransmitReceive(&hspi3, tx, rx, 2U, 100U) == HAL_OK){
        r_data = ((uint16_t)rx[0] << 8) | rx[1];
    }
    DRV_CS_CANCEL();
    return r_data;
}

/**
*   @brief DRV8301写数据,返回值是状态寄存器1
*
*/
uint16_t DRV_8301_Write(uint8_t addr, uint16_t data){
    return DRV_8301_ReadWrite(((uint16_t)addr << 11) | (data & 0x07FF));
}

/**
*   @brief 读寄存器：第一帧发命令，第二帧取回数据
*
*/
uint16_t DRV_8301_Read(uint8_t addr){
    uint16_t cmd = 0x8000 | ((uint16_t)addr << 11);
    DRV_8301_ReadWrite(cmd);
    return (DRV_8301_ReadWrite(cmd) & 0x07FF);
}

/**
*   @brief DRV8301初始化
*
*/
void DRV_8301_Init(void){
    uint32_t SO1_Current = 0,SO2_Current = 0;
    // 三相占空比固定为50%，在零线电压下多次采样获取零偏置
    DRV_Set_PWM(PWM_ARR / 2, PWM_ARR / 2, PWM_ARR / 2);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_4);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3);
    HAL_TIMEx_PWMN_Start(&htim1, TIM_CHANNEL_1);
    HAL_TIMEx_PWMN_Start(&htim1, TIM_CHANNEL_2);
    HAL_TIMEx_PWMN_Start(&htim1, TIM_CHANNEL_3);
    DRV8301_ENGATE();
    DRV_8301_Write(0x02, CONTROL_REGISTER2_DATA);
    DRV_8301_Write(0x03, CONTROL_REGISTER3_DATA);
    HAL_Delay(100);
    for (uint8_t i = 0; i<200; i++) {
        SO1_Current += current_injected_raw[0];
        SO2_Current += current_injected_raw[1];
        HAL_Delay(1);
    }
    offset_current1 = (SO1_Current/200);
    offset_current2 = (SO2_Current/200);
    uart_printf("%ld, %ld\r\n",offset_current1,offset_current2);

    // 回读校验
    if ((DRV_8301_Read(0x02) != CONTROL_REGISTER2_DATA) || (DRV_8301_Read(0x03) != CONTROL_REGISTER3_DATA)) { 
        uart_printf("DRV8301 Init Fail\r\n");
    }else {
        uart_printf("DRV8301 Init Success\r\n");
    }
}

/**
*   @brief 设置占空比
*
*/
void DRV_Set_PWM(uint16_t ccr_a, uint16_t ccr_b, uint16_t ccr_c){
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, ccr_a);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, ccr_b);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, ccr_c);
}

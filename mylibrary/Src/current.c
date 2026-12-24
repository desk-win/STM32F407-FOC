#include "current.h"
#include "adc.h"
#include "stm32f407xx.h"
#include "stm32f4xx_hal_adc_ex.h"
#include <stddef.h>
#include <stdint.h>
#include "foc.h"
#include "stm32f4xx_hal_def.h"
#include "angle_correct.h"
#include "foc_smo.h"

float iqtarget = 0.0f;


volatile uint32_t current_injected_raw[CURRENT_ADC_CHANNEL_COUNT];
uint32_t offset_current1,offset_current2;
static volatile uint8_t current_injected_ready;
static uint8_t current_initialized;
volatile uint32_t current_injected_callback_count;

// 将ADC读数转化成电压值
static float Current_RawToVoltage(uint16_t raw)
{
    return ((float)raw * CURRENT_ADC_REF_VOLTAGE) / CURRENT_ADC_MAX_VALUE;
}

// 减去初始偏置量
static float Current_VoltageToAmps(float voltage, float zero_adc)
{
    const float zero_voltage =
        (zero_adc * CURRENT_ADC_REF_VOLTAGE) / CURRENT_ADC_MAX_VALUE;

    return (voltage - zero_voltage) / (SAMPLING_R * CURRENT_MUL);
}

// 初始化函数
HAL_StatusTypeDef Current_Init(void)
{
    // 防止重复初始化
    if (current_initialized){
        return HAL_OK;
    }
    HAL_ADCEx_InjectedStart_IT(&hadc1);
    current_initialized = 1U;
    return HAL_OK;
}

HAL_StatusTypeDef Current_Read(Current_Data_t *data)
{
    if ((data == NULL) || (current_initialized == 0U) || (current_injected_ready == 0U)){
        return HAL_BUSY;
    }
    data->so1_raw = (uint16_t)current_injected_raw[0];
    data->so2_raw = (uint16_t)current_injected_raw[1];
    data->so1_voltage = Current_RawToVoltage(data->so1_raw);
    data->so2_voltage = Current_RawToVoltage(data->so2_raw);
    data->current_a = Current_VoltageToAmps(data->so1_voltage,
                                            offset_current1);
    data->current_b = Current_VoltageToAmps(data->so2_voltage,
                                            offset_current2);
    data->current_c = (0.0f - data->current_a - data->current_b);
    return HAL_OK;
}

void HAL_ADCEx_InjectedConvCpltCallback(ADC_HandleTypeDef *hadc){
    if (hadc == &hadc1) {
        current_injected_callback_count++;
        current_injected_raw[0] = HAL_ADCEx_InjectedGetValue(hadc, ADC_INJECTED_RANK_1);
        current_injected_raw[1] = HAL_ADCEx_InjectedGetValue(hadc, ADC_INJECTED_RANK_2);
        __DMB();
        current_injected_ready = 1U;
        FOC_SmoControl();
        // FOC_Run();
        // Open_Loop_Test();
    }
}


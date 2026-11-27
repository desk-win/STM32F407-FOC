#ifndef __CURRENT_H
#define __CURRENT_H

#include "main.h"

#define SAMPLING_R  0.05f           // 采样电阻
#define CURRENT_MUL 10              // 放大倍数
#define CURRENT_ADC_REF_VOLTAGE 3.3f
#define CURRENT_ADC_MAX_VALUE   4095.0f
#define CURRENT_SO1_ZERO_ADC    2048.0f
#define CURRENT_SO2_ZERO_ADC    2048.0f
#define CURRENT_ADC_CHANNEL_COUNT 2U        // 两个ADC通道

extern float iqtarget;
extern volatile uint32_t current_injected_callback_count;
extern volatile uint32_t current_injected_raw[CURRENT_ADC_CHANNEL_COUNT];
extern uint32_t offset_current1,offset_current2;

typedef struct
{
    uint16_t so1_raw;
    uint16_t so2_raw;
    float so1_voltage;
    float so2_voltage;
    float current_a;
    float current_b;
    float current_c;
} Current_Data_t;

HAL_StatusTypeDef Current_Init(void);
HAL_StatusTypeDef Current_Read(Current_Data_t *data);



#endif

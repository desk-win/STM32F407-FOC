#ifndef __DRV8301_H
#define __DRV8301_H

#include <stdint.h>

#define DRV_CS_SELECT() HAL_GPIO_WritePin(MOTOR_CS_GPIO_Port, MOTOR_CS_Pin, GPIO_PIN_RESET)
#define DRV_CS_CANCEL() HAL_GPIO_WritePin(MOTOR_CS_GPIO_Port, MOTOR_CS_Pin, GPIO_PIN_SET)

// pwm波采用中心对齐模式，频率为25kHz
#define PWM_ARR         480



void DRV_8301_Init(void);
void DRV_Set_PWM(uint16_t ccr_a, uint16_t ccr_b, uint16_t ccr_c);
uint16_t DRV_8301_Read(uint8_t addr);


#endif

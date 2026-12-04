#ifndef __FOC_H
#define __FOC_H

#include "stm32f4xx_hal.h"
#include <stdint.h>

extern volatile float loop_angle;


extern volatile uint8_t buffer_full;
extern volatile uint32_t foc_run_entry_count;
extern volatile uint32_t foc_run_exec_count;
extern float test_uq,test_ud;

/********外部申明值*******/
extern float current_kp;
extern volatile float current_angle;
extern uint8_t smo_button;
/**************************/
typedef struct
{
    uint8_t sector;
    float t1;
    float t2;
    float t0;  /* V0 (000) duration */
    float t7;  /* V7 (111) duration */
    float duty_a;
    float duty_b;
    float duty_c;
} FOC_Duty_Data_t;

void FOC_Clarke(float f_a, float f_b, float f_c, float *f_alpha, float *f_beta);
void FOC_Park(float f_alpha, float f_beta, float theta, float *f_q, float *f_d);
void FOC_RePark(float f_d, float f_q, float theta, float *f_alpha, float *f_beta);
uint8_t FOC_Get_Sector(float Ualpha, float Ubeta);
void FOC_Get_Duty(float Ualpha, float Ubeta, float Udc, float Ts,
                  FOC_Duty_Data_t *data);
void FOC_SVPWM(float f_alpha, float f_beta, float vdc,
               float *duty_a, float *duty_b, float *duty_c);






void FOC_Init(float bus_voltage);
void FOC_SetBusVoltage(float bus_voltage);
void Loop_AngleRead(void);
void FOC_Run(void);

#endif


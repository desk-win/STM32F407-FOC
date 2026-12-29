#ifndef __FOC_H
#define __FOC_H

#include "stm32f4xx_hal.h"
#include <stdint.h>


#define BLDC_LQ     0.0008f         // Lq
#define BLDC_LD     0.0008f         // Ld
#define BLDC_PSI_F  0.0036f         // 磁链
#define BLDC_POLE_PAIRS   7.0f      // 极对数（与 AS5600_POLE_PAIRS 一致）
#define BLDC_INERTIA_J    4e-6f     // 转动惯量 kg·m^2
#define BLDC_KT           (1.5f * BLDC_POLE_PAIRS * BLDC_PSI_F)  // 力矩常数 N·m/A (等幅值Clarke)
#define BLDC_B0           (BLDC_KT / BLDC_INERTIA_J)             // rad/(s^2 * A)


extern volatile float loop_angle;
extern volatile float current_angle;
extern volatile float loop_speed;
extern volatile float loop_speed_obs;
extern uint16_t raw_angle;

extern float speed_target;
extern float position_target;
extern volatile uint8_t buffer_full;
extern volatile uint32_t foc_run_entry_count;
extern volatile uint32_t foc_run_exec_count;
extern uint8_t foc_button;
extern float id_target, iq_target;
extern float FocElectricalOffset;
/********外部申明值*******/
extern float current_kp;

extern uint8_t smo_button;
extern uint8_t ekf_button;
extern uint8_t speed_obs_use_button;
// 测试打印的id、iq
extern volatile float test_id,test_iq;
// 测试打印的uq、ud
extern float test_uq,test_ud;
// 测试打印三相电流
extern float test_ia,test_ib ,test_ic,test_err;

extern float speed_kp,speed_ki;

extern uint8_t printf_idq, printf_idq_done;
extern float logiqbuf[2048][6];

/**************************/
typedef enum {
    CAL_OFF = 0, 
    CAL_HOLD, 
    CAL_ACCEL, 
    CAL_MEAS, 
    CAL_DONE
} cal_state_t;

extern volatile cal_state_t cal_state;
extern float cal_err_f, cal_err_r;
extern float cal_r_f, cal_r_r;
extern float cal_gamma, cal_delta, cal_result;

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

void FOC_ApplyDuty(float duty_a, float duty_b, float duty_c);

float FOC_WrapAngle(float angle);
void Dump_EncErr(void);
void Calib_Start(void);

typedef struct
{
    float theta_e;      /* PLL 追踪的电角度 [0, 2pi) rad */
    float omega_e;      /* PLL 估计的电角速度 rad/s */
    float integral;     /* PLL 积分项（电角速度 rad/s） */
    float err;          /* 最近一次鉴相误差 [-pi, pi) rad */
    float kp;           /* PLL 比例增益 */
    float ki;           /* PLL 积分增益 */
    float omega_max;    /* 电角速度限幅 rad/s */
    uint8_t initialized;/* 是否已完成初始对齐 */
} Angle_PLL_t;

extern Angle_PLL_t angle_pll;

void FOC_AnglePLL_Init(Angle_PLL_t *pll);
void FOC_AnglePLL_Correct(Angle_PLL_t *pll, float meas_angle, float dt_s);
float FOC_AnglePLL_Predict(Angle_PLL_t *pll, float dt_s);

typedef struct
{
    float theta_hat;    /* 估计机械角度 rad */
    float omega_hat;    /* 估计机械角速度 rad/s */
    float d_hat;        /* 估计扰动加速度 rad/s^2（含摩擦/负载/参数误差） */
    float b0;           /* Kt / J, rad/(s^2 * A) */
    float wo;           /* 观测器带宽 rad/s */
    float ts;           /* 更新周期 s */
    float omega_max;    /* 角速度限幅 rad/s */
    float d_max;        /* 扰动加速度限幅 rad/s^2 */
    uint8_t initialized;/* 是否已完成初始对齐 */
} Speed_Obs_t;

extern Speed_Obs_t speed_obs;

void FOC_SpeedObs_Init(Speed_Obs_t *obs);
void FOC_SpeedObs_Step(Speed_Obs_t *obs, float theta_meas, float iq_avg);

void FOC_Init(float bus_voltage);
void FOC_SetBusVoltage(float bus_voltage);
void Loop_AngleRead(void);
void FOC_Run(void);

#endif


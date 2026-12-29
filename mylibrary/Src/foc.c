#include "foc.h"
#include "as5600.h"
#include "current.h"
#include "drv8301.h"
#include "dwt.h"
#include "main.h"
#include "pid.h"
#include "stm32f4xx_hal.h"
#include "tim.h"
#include "usart.h"
#include <math.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include "tft.h"
#include "foc_smo.h"
#include "foc_ekf.h"
#include "mtpa_v.h"



#define SQRT3       1.7320508f
#define SQRT3OF3    0.577350f
#define SQRT3OF2    0.866025f        // 2分之根号3的值
#define TWO_THIRDS  0.6666667f
#define FOC_BUS_VOLTAGE_DEFAULT 12.6f
#define FOC_BUS_VOLTAGE_MIN      1.0f
#define FOC_BUS_VOLTAGE_MAX      100.0f

volatile float current_angle = 0.0f;        // 电角度
volatile float loop_angle = 0.0f;           // 多圈机械角度
volatile float loop_speed = 0.0f;           // 用机械角度计算得到
volatile float loop_speed_obs = 0.0f;       // 带iq前馈速度观测器输出(rad/s)
uint16_t raw_angle = 0;
uint8_t foc_button = 1;
uint8_t speed_obs_use_button = 1;           // 1: 速度环使用观测器速度; 0: 使用原loop_speed

uint8_t printf_idq = 0, printf_idq_done = 0;
float logiqbuf[2048][6];

/**
*   @brief 对输入变量进行克拉克变换
*
*
*/
void FOC_Clarke(float f_a, float f_b, float f_c, float *f_alpha, float *f_beta){
    /* 归一化克拉克变换，保持电流幅值不变 */
    *f_alpha = TWO_THIRDS * (f_a - ((f_b + f_c) * 0.5f));
    *f_beta = (f_b - f_c) * SQRT3OF3;
}

/**
*   @brief 对输入变量进行帕克变换
*
*/
void FOC_Park(float f_alpha, float f_beta, float theta, float *f_q, float *f_d){
    float s = sinf(theta), c = cosf(theta);
    *f_d =  f_alpha*c + f_beta*s;
    *f_q = -f_alpha*s + f_beta*c;
}

/**
*   @brief 对输入变量进行反帕克变换
*
*/
void FOC_RePark(float f_d, float f_q, float theta, float *f_alpha, float *f_beta){
    float s = sinf(theta), c = cosf(theta);
    *f_alpha = f_d*c - f_q*s;
    *f_beta = f_d*s + f_q*c;
}

/**
*   @brief 判断扇区号
*
*/
uint8_t FOC_Get_Sector(float Ualpha, float Ubeta){
    float absUa = fabsf(Ualpha);
    if (Ubeta >= 0.0f)                          // 上半平面：I、II、III
    {
        if (Ubeta > SQRT3 * absUa) return 2;    // II  : Uβ/|Uα| > √3
        else if (Ualpha > 0.0f) return 1;       // I   : Uα>0, Uβ/Uα < √3
        else return 3;                          // III : Uα<0, Uβ/|Uα| < √3
    }else                                       // 下半平面：IV、V、VI
    {
        if (-Ubeta > SQRT3 * absUa) return 5;   // V   : -Uβ/|Uα| > √3
        else if (Ualpha < 0.0f) return 4;       // IV  : Uα<0, -Uβ/|Uα| < √3
        else return 6;                          // VI  : Uα>0, -Uβ/Uα < √3
    }
}


static float FOC_ClampDuty(float duty)
{
    if (duty < 0.0f) return 0.0f;
    if (duty > 1.0f) return 1.0f;
    return duty;
}

/**
*   @brief 根据扇区号、Uα、Uβ得到各个时间占比
*
*/
void FOC_Get_Duty(float Ualpha, float Ubeta, float Udc, float Ts, FOC_Duty_Data_t *data)
{
    float K;
    float sum;

    if (data == NULL) return;

    if ((Udc <= 0.0f) || (Ts <= 0.0f))
    {
        data->sector = 0U;
        data->t1 = 0.0f;
        data->t2 = 0.0f;
        data->t0 = 0.0f;
        data->t7 = 0.0f;
        data->duty_a = 0.5f;
        data->duty_b = 0.5f;
        data->duty_c = 0.5f;
        return;
    }

    data->sector = FOC_Get_Sector(Ualpha, Ubeta);
    K = Ts / Udc;

    switch (data->sector)
    {
        case 1U:
            data->t1 = K * (1.5f * Ualpha - SQRT3OF2 * Ubeta);
            data->t2 = K * (SQRT3 * Ubeta);
            break;
        case 2U:
            data->t1 = K * (1.5f * Ualpha + SQRT3OF2 * Ubeta);
            data->t2 = K * (-1.5f * Ualpha + SQRT3OF2 * Ubeta);
            break;
        case 3U:
            data->t1 = K * (SQRT3 * Ubeta);
            data->t2 = K * (-1.5f * Ualpha - SQRT3OF2 * Ubeta);
            break;
        case 4U:
            data->t1 = K * (-1.5f * Ualpha + SQRT3OF2 * Ubeta);  // U180
            data->t2 = K * (-SQRT3 * Ubeta);                     // U240
            break;
        case 5U:
            data->t1 = K * (-1.5f * Ualpha - SQRT3OF2 * Ubeta);
            data->t2 = K * (1.5f * Ualpha - SQRT3OF2 * Ubeta);
            break;
        case 6U:
            data->t1 = K * (-SQRT3 * Ubeta);                     // U300
            data->t2 = K * (1.5f * Ualpha + SQRT3OF2 * Ubeta);   // U0
            break;
        default:
            data->sector = 0U;
            data->t1 = 0.0f;
            data->t2 = 0.0f;
            data->t0 = 0.0f;
            data->t7 = 0.0f;
            data->duty_a = 0.5f;
            data->duty_b = 0.5f;
            data->duty_c = 0.5f;
            return;
    }

    if (data->t1 < 0.0f) data->t1 = 0.0f;
    if (data->t2 < 0.0f) data->t2 = 0.0f;

    sum = data->t1 + data->t2;
    if (sum > Ts)
    {
        const float scale = Ts / sum;
        data->t1 *= scale;
        data->t2 *= scale;
        sum = Ts;
    }

    data->t0 = (Ts - sum) * 0.5f;
    data->t7 = data->t0;

    switch (data->sector)
    {
        case 1U:
            data->duty_a = FOC_ClampDuty((data->t1 + data->t2 + data->t7) / Ts);
            data->duty_b = FOC_ClampDuty((data->t2 + data->t7) / Ts);
            data->duty_c = FOC_ClampDuty(data->t7 / Ts);
            break;

        case 2U:
            data->duty_a = FOC_ClampDuty((data->t1 + data->t7) / Ts);
            data->duty_b = FOC_ClampDuty((data->t1 + data->t2 + data->t7) / Ts);
            data->duty_c = FOC_ClampDuty(data->t7 / Ts);
            break;

        case 3U:
            data->duty_a = FOC_ClampDuty(data->t7 / Ts);
            data->duty_b = FOC_ClampDuty((data->t1 + data->t2 + data->t7) / Ts);
            data->duty_c = FOC_ClampDuty((data->t2 + data->t7) / Ts);
            break;

        case 4U:
            data->duty_a = FOC_ClampDuty(data->t7 / Ts);
            data->duty_b = FOC_ClampDuty((data->t1 + data->t7) / Ts);
            data->duty_c = FOC_ClampDuty((data->t1 + data->t2 + data->t7) / Ts);
            break;

        case 5U:
            data->duty_a = FOC_ClampDuty((data->t2 + data->t7) / Ts);
            data->duty_b = FOC_ClampDuty(data->t7 / Ts);
            data->duty_c = FOC_ClampDuty((data->t1 + data->t2 + data->t7) / Ts);
            break;

        case 6U:
            data->duty_a = FOC_ClampDuty((data->t1 + data->t2 + data->t7) / Ts);
            data->duty_b = FOC_ClampDuty(data->t7 / Ts);
            data->duty_c = FOC_ClampDuty((data->t1 + data->t7) / Ts);
            break;

        default:
            break;
    }
}




/***************************/

/* 最小可转 FOC 链路参数，首次测试请使用限流电源并空载运行 */
#define FOC_TWO_PI                 6.2831853f
#define FOC_PI                     3.14159265f
#define FOC_CURRENT_DT_S           0.00004f     /* 25kHz 电流环周期: 40us */
#define FOC_SPEED_DIV              10U          /* 速度环分频: 25kHz / 10 = 2.5kHz */
#define FOC_SPEED_DT_S             (FOC_CURRENT_DT_S * (float)FOC_SPEED_DIV) /* 400us */
#define FOC_SPEED_OBS_WO_RAD_S     250.0f       /* 速度观测器带宽 rad/s (~32Hz, 可按噪声与动态调整) */
#define FOC_SPEED_OBS_OMEGA_MAX    500.0f       /* 观测速度限幅 rad/s */
#define FOC_SPEED_OBS_D_MAX        50000.0f     /* 扰动加速度限幅 rad/s^2 */
#define FOC_ANGLE_UPDATE_DT_S      0.0002f      /* TIM2 角度更新周期: 200us */
#define FOC_PLL_WN_RAD_S           250.0f       /* PLL 自然角频率 rad/s (~40Hz 带宽) */
#define FOC_PLL_ZETA               0.707f       /* PLL 阻尼比 */
#define FOC_PLL_KP                 (2.0f * FOC_PLL_ZETA * FOC_PLL_WN_RAD_S)
#define FOC_PLL_KI                 (FOC_PLL_WN_RAD_S * FOC_PLL_WN_RAD_S)
#define FOC_PLL_OMEGA_MAX_RAD_S    2000.0f      /* 电角速度限幅 rad/s */
#define FOC_PLL_MAX_DT_S           0.001f       /* 单次矫正积分 dt 上限: 1ms */
#define FOC_ALIGN_CURRENT_A        0.80f
#define FOC_ALIGN_TIME_MS          2000U
#define FOC_IQ_LIMIT_A             0.50f
#define FOC_CURRENT_KP             0.50f
#define FOC_CURRENT_KI             0.005f
#define FOC_INTEGRAL_LIMIT_A       5.0f
#define FOC_VOLTAGE_LIMIT_V        5.0f
#define FOC_USE_VOLTAGE_TEST       1
#define FOC_TEST_UQ_V              0.80f
#define LOOP_SPEED_MIN_DT_US       50U
#define LOOP_SPEED_MAX_DT_US       20000U
#define LOOP_SPEED_ZERO_TIMEOUT_US 50000U
#define LOOP_SPEED_FILTER_ALPHA    0.25f

static PID_Control_t FocPidD;
static PID_Control_t FocPidQ;
static PID_Control_t FocPidPosition;
static PID_Control_t FocPidSpeed;
Angle_PLL_t angle_pll;
Speed_Obs_t speed_obs;
static float speed_obs_iq_sum = 0.0f;
static uint8_t speed_obs_iq_count = 0U;
static float speed_obs_last_iq_avg = 0.0f;
float FocElectricalOffset;
static uint8_t FocReady;
static volatile float FocBusVoltage = FOC_BUS_VOLTAGE_DEFAULT;
static float loop_speed_last_angle;
static uint32_t loop_speed_last_time_us;
static uint8_t loop_speed_initialized;

// 角度归一到0~2pi
float FOC_WrapAngle(float angle)
{
    angle = fmodf(angle, FOC_TWO_PI);
    if (angle < 0.0f) {
        angle += FOC_TWO_PI;
    }
    return angle;
}

// 角度误差归一到[-pi, pi)
static float FOC_WrapAnglePi(float angle)
{
    while (angle >= FOC_PI) {
        angle -= FOC_TWO_PI;
    }
    while (angle < -FOC_PI) {
        angle += FOC_TWO_PI;
    }
    return angle;
}

/**
*   @brief 初始化角度 PLL
*
*/
void FOC_AnglePLL_Init(Angle_PLL_t *pll)
{
    if (pll == NULL) {
        return;
    }
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    pll->theta_e = 0.0f;
    pll->omega_e = 0.0f;
    pll->integral = 0.0f;
    pll->err = 0.0f;
    pll->kp = FOC_PLL_KP;
    pll->ki = FOC_PLL_KI;
    pll->omega_max = FOC_PLL_OMEGA_MAX_RAD_S;
    pll->initialized = 0U;
    __set_PRIMASK(primask);
}

/**
*   @brief 200us 读取到矫正电角度时调用，更新 PLL 速度估计与积分项
*
*/
void FOC_AnglePLL_Correct(Angle_PLL_t *pll, float meas_angle, float dt_s)
{
    if ((pll == NULL) || (dt_s <= 0.0f) || (!isfinite(meas_angle))) {
        return;
    }

    float wrapped_meas = FOC_WrapAngle(meas_angle);
    uint32_t primask = __get_PRIMASK();
    __disable_irq();

    if (pll->initialized == 0U) {
        pll->theta_e = wrapped_meas;
        pll->omega_e = 0.0f;
        pll->integral = 0.0f;
        pll->err = 0.0f;
        pll->initialized = 1U;
        __set_PRIMASK(primask);
        return;
    }

    float err = FOC_WrapAnglePi(wrapped_meas - pll->theta_e);
    pll->err = err;

    pll->integral += pll->ki * err * dt_s;
    if (pll->integral > pll->omega_max) {
        pll->integral = pll->omega_max;
    } else if (pll->integral < -pll->omega_max) {
        pll->integral = -pll->omega_max;
    }

    float omega = pll->kp * err + pll->integral;
    if (omega > pll->omega_max) {
        omega = pll->omega_max;
    } else if (omega < -pll->omega_max) {
        omega = -pll->omega_max;
    }
    pll->omega_e = omega;

    __set_PRIMASK(primask);
}

/**
*   @brief 25kHz 电流环调用，按估计电角速度连续外推电角度
*
*/
float FOC_AnglePLL_Predict(Angle_PLL_t *pll, float dt_s)
{
    if (pll == NULL) {
        return current_angle;
    }

    uint32_t primask = __get_PRIMASK();
    __disable_irq();

    if (pll->initialized == 0U) {
        float fallback = current_angle;
        __set_PRIMASK(primask);
        return fallback;
    }

    float theta = pll->theta_e + pll->omega_e * dt_s;
    if (theta >= FOC_TWO_PI) {
        theta -= FOC_TWO_PI;
    } else if (theta < 0.0f) {
        theta += FOC_TWO_PI;
    }
    if ((theta >= FOC_TWO_PI) || (theta < 0.0f)) {
        theta = FOC_WrapAngle(theta);
    }
    pll->theta_e = theta;

    __set_PRIMASK(primask);
    return theta;
}

/**
*   @brief 初始化带 iq 前馈的三阶机械速度观测器 (LESO)
*
*/
void FOC_SpeedObs_Init(Speed_Obs_t *obs)
{
    if (obs == NULL) {
        return;
    }
    obs->theta_hat = 0.0f;
    obs->omega_hat = 0.0f;
    obs->d_hat = 0.0f;
    obs->b0 = BLDC_B0;
    obs->wo = FOC_SPEED_OBS_WO_RAD_S;
    obs->ts = FOC_SPEED_DT_S;
    obs->omega_max = FOC_SPEED_OBS_OMEGA_MAX;
    obs->d_max = FOC_SPEED_OBS_D_MAX;
    obs->initialized = 0U;
    speed_obs_iq_sum = 0.0f;
    speed_obs_iq_count = 0U;
    speed_obs_last_iq_avg = 0.0f;
    loop_speed_obs = 0.0f;
}

/**
*   @brief 每个速度周期调用一次，利用连续机械角和平均实测 iq 更新速度估计
*
*/
void FOC_SpeedObs_Step(Speed_Obs_t *obs, float theta_meas, float iq_avg)
{
    if ((obs == NULL) || (!isfinite(theta_meas)) || (!isfinite(iq_avg))) {
        return;
    }

    if (obs->initialized == 0U) {
        obs->theta_hat = theta_meas;
        obs->omega_hat = 0.0f;
        obs->d_hat = 0.0f;
        obs->initialized = 1U;
        return;
    }

    float wo = obs->wo;
    float b1 = 3.0f * wo;
    float b2 = 3.0f * wo * wo;
    float b3 = wo * wo * wo;

    float err = theta_meas - obs->theta_hat;

    float theta_next = obs->theta_hat + obs->ts * (obs->omega_hat + b1 * err);
    float omega_next = obs->omega_hat + obs->ts * (obs->b0 * iq_avg + obs->d_hat + b2 * err);
    float d_next = obs->d_hat + obs->ts * (b3 * err);

    if (omega_next > obs->omega_max) {
        omega_next = obs->omega_max;
    } else if (omega_next < -obs->omega_max) {
        omega_next = -obs->omega_max;
    }

    if (d_next > obs->d_max) {
        d_next = obs->d_max;
    } else if (d_next < -obs->d_max) {
        d_next = -obs->d_max;
    }

    obs->theta_hat = theta_next;
    obs->omega_hat = omega_next;
    obs->d_hat = d_next;
}

float current_kp = 0.15f;
// 电流Iq PID
void FOC_IqPID(PID_Control_t *pid)
{
    pid->error = 0.0f;
    pid->last_error = 0.0f;
    pid->integral = 0.0f;
    pid->pid_kp = 1.1f;
    pid->pid_ki = 4000.0f;
    pid->pid_kd = 0.0f;
    pid->output_max = 7.0f;
    pid->output_min = -7.0f;
}
// 电流Id PID
void FOC_IdPID(PID_Control_t *pid)
{
    pid->error = 0.0f;
    pid->last_error = 0.0f;
    pid->integral = 0.0f;
    pid->pid_kp = 1.1f;
    pid->pid_ki = 4400.0f;
    pid->pid_kd = 0.0f;
    pid->output_max = 7.0f;
    pid->output_min = -7.0f;
}

// 位置PID
void FOC_PositionPID(PID_Control_t *pid){
    pid->error = 0.0f;
    pid->last_error = 0.0f;
    pid->integral = 0.0f;
    pid->pid_kp = 31.0f;
    pid->pid_ki = 0.0f;
    pid->pid_kd = 0.0f;
    pid->output_max = 40.0f;
    pid->output_min = -40.0f;
}
float speed_kp = 0.0214f,speed_ki = 1.05f;
// 速度PID
void FOC_SpeedPID(PID_Control_t *pid){
    pid->error = 0.0f;
    pid->last_error = 0.0f;
    pid->integral = 0.0f;
    pid->pid_kp = 0.0214f;
    pid->pid_ki = 1.05f;
    pid->pid_kd = 0.0f;
    pid->output_max = 2.0f;
    pid->output_min = -2.0f;
}


void FOC_ApplyDuty(float duty_a, float duty_b, float duty_c)
{
    uint32_t period = __HAL_TIM_GET_AUTORELOAD(&htim1);
    float arr = (float)period;

    duty_a = FOC_ClampDuty(duty_a);
    duty_b = FOC_ClampDuty(duty_b);
    duty_c = FOC_ClampDuty(duty_c);
    DRV_Set_PWM((uint16_t)(duty_a * arr + 0.5f),
                (uint16_t)(duty_b * arr + 0.5f),
                (uint16_t)(duty_c * arr + 0.5f));
}

// 位置环
float FOC_PositionStep(float measure_angle, float target_angle){
    float postition = PID_Update(&FocPidPosition, measure_angle, target_angle);
    return postition;
}

// 速度环
float FOC_SpeedSetp(float measure_speed, float target_speed){
    // if ((printf_idq == 1) && (printf_idq_done==0)) {
    //     static uint16_t log_index = 0;
    //     if (log_index >= 1000) {
    //         target_speed = 80.0f;
    //     }
    //     logiqbuf[log_index][0] = target_speed;
    //     logiqbuf[log_index][1] = loop_speed;
    //     logiqbuf[log_index][2] = speed_obs.omega_hat;
    //     // logiqbuf[log_index][3] = speed_obs_last_iq_avg;
    //     // logiqbuf[log_index][4] = speed_obs.d_hat;
    //     log_index++;
    //     if (log_index >= 2048) {
    //         log_index = 0;
    //         printf_idq = 0;
    //         printf_idq_done = 1;
            
    //     }
    // }
    float speed = PID_Update(&FocPidSpeed, measure_speed, target_speed);
    return speed;
}

#define LUT_N 64                       // 把一圈机械角分成 64 份（每份 5.6°）



/*******************无感SMO开关******************/
uint8_t smo_button = 0;
/************************************************/
/*******************无感EKF开关******************/
uint8_t ekf_button = 0;
/************************************************/
volatile uint8_t buffer_full = 0;
volatile float test_id = 0,test_iq = 0;
float test_uq = 0,test_ud = 0;
float test_ia = 0,test_ib = 0,test_ic = 0;
// 测试err
float test_err = 0;
// 电流环
static HAL_StatusTypeDef FOC_CurrentStep(float theta, float id_target, float iq_target)
{
    Current_Data_t current;
    float i_alpha, i_beta, i_q, i_d;
    float uq_pi, ud_pi, uq_f, ud_f, u_alpha, u_beta;
    float duty_a, duty_b, duty_c;
    float bus_voltage = FocBusVoltage;

    /* 1. 读取三相电流，第三相由基尔霍夫电流定律得到 */
    if (Current_Read(&current) != HAL_OK) {
        uart_printf("read current fail\r\n");
    }
    /* 2. 三相电流做克拉克变换得到 alpha/beta 电流 */
    FOC_Clarke(current.current_a, current.current_b, current.current_c, &i_alpha, &i_beta);
    /* 3. 用转子电角度做帕克变换得到 d/q 电流 */
    FOC_Park(i_alpha, i_beta, theta, &i_q, &i_d);
    /* 累加实测 iq，供速度环观测器每 10 拍取平均 */
    speed_obs_iq_sum += i_q;
    speed_obs_iq_count++;
    /* 4. d/q 轴电流 PI 调节，输出 d/q 轴电压 */
    // if ((printf_idq == 1) && (printf_idq_done==0)) {
    //     static uint16_t log_index = 0;
    //     logiqbuf[log_index][0] = i_d;
    //     logiqbuf[log_index][1] = i_q;
    //     logiqbuf[log_index][2] = current.current_a;
    //     logiqbuf[log_index][3] = current.current_b;
    //     logiqbuf[log_index][4] = current.current_c;
    //     log_index++;
    //     if (log_index >= 1000) {
    //         iq_target = 0.6f;
    //     }
    //     if (log_index >= 2048) {
    //         log_index = 0;
    //         printf_idq = 0;
    //         printf_idq_done = 1;
            
    //     }
    // }
    ud_pi = PID_Update(&FocPidD, i_d, id_target);
    uq_pi = PID_Update(&FocPidQ, i_q, iq_target);
    
    /*************************dq轴解耦和反电动势前馈************************/
    float omega_e = loop_speed_obs * BLDC_POLE_PAIRS;
    ud_f = -omega_e * BLDC_LQ * i_q;
    uq_f = omega_e * BLDC_LD * i_d + omega_e * BLDC_PSI_F;
    float u_d = ud_pi + ud_f;
    float u_q = uq_pi + uq_f;
    voltage_limit(bus_voltage, u_d, u_q, &u_d, &u_q);
    /*********************************************************************/
    /* 5. 反帕克变换得到 alpha/beta 电压 */
    test_ud = i_d;
    test_uq = i_q;
    FOC_RePark(u_d, u_q, theta, &u_alpha, &u_beta);
    /* 6. SVPWM 计算三相占空比 */
    FOC_SVPWM(u_alpha, u_beta, bus_voltage, &duty_a, &duty_b, &duty_c);
    /* 7. 将占空比写入 TIM1 三路比较寄存器 */
    FOC_ApplyDuty(duty_a, duty_b, duty_c);
    return HAL_OK;
}


void FOC_SVPWM(float f_alpha, float f_beta, float vdc,
               float *duty_a, float *duty_b, float *duty_c)
{
    FOC_Duty_Data_t duty;

    if ((duty_a == NULL) || (duty_b == NULL) || (duty_c == NULL)) {
        return;
    }
    FOC_Get_Duty(f_alpha, f_beta, vdc, 1.0f, &duty);
    *duty_a = duty.duty_a;
    *duty_b = duty.duty_b;
    *duty_c = duty.duty_c;
}

void FOC_SetBusVoltage(float bus_voltage)
{
    if ((bus_voltage >= FOC_BUS_VOLTAGE_MIN) &&
        (bus_voltage <= FOC_BUS_VOLTAGE_MAX)) {
        FocBusVoltage = bus_voltage;
    }
}

void FOC_Init(float bus_voltage)
{
    FOC_SetBusVoltage(bus_voltage);
    FocElectricalOffset = 0.0f;
    FocReady = 0U;
    FOC_IdPID(&FocPidD);
    FOC_IqPID(&FocPidQ);
    FOC_PositionPID(&FocPidPosition);
    FOC_SpeedPID(&FocPidSpeed);
    /* 三相占空比设为 50%，使线电压初始为零 */
    FOC_ApplyDuty(0.5f, 0.5f, 0.5f);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3);
    HAL_TIMEx_PWMN_Start(&htim1, TIM_CHANNEL_1);
    HAL_TIMEx_PWMN_Start(&htim1, TIM_CHANNEL_2);
    HAL_TIMEx_PWMN_Start(&htim1, TIM_CHANNEL_3);

    /* 固定电角度注入 d 轴电流，把转子拉到已知位置 */
    for (uint8_t i = 0; i<100; i++) {
        float u_alpha, u_beta;
        float duty_a, duty_b, duty_c;
        FOC_RePark(0.8f, 0.0f, 0.0f, &u_alpha, &u_beta);
        FOC_SVPWM(u_alpha, u_beta, FocBusVoltage, &duty_a, &duty_b, &duty_c);
        FOC_ApplyDuty(duty_a, duty_b, duty_c);
        HAL_Delay(20);
    }
    
    /* 读取对齐后的电角度，计算后续运行使用的角度偏置 */
    AS5600_ReadMechanicalElectricalAngles(NULL, NULL, &FocElectricalOffset);
    FocElectricalOffset = FOC_WrapAngle(FocElectricalOffset);
    // 对齐老是不一样，直接给0.85,多次测量合适的结果
    FocElectricalOffset = 1.3770f;
    FOC_AnglePLL_Init(&angle_pll);
    FOC_SpeedObs_Init(&speed_obs);
    FocReady = 1U;
}

// 编码器角度修正表
static const float enc_lut[LUT_N] = {
    -0.1683f, -0.1755f, -0.1706f, -0.1575f, -0.1334f, -0.1008f, -0.0819f, -0.0531f,
    -0.0147f,  0.0375f,  0.0816f,  0.1178f,  0.1624f,  0.2272f,  0.2998f,  0.3656f,
     0.3907f,  0.3979f,  0.4169f,  0.4302f,  0.4132f,  0.3452f,  0.2574f,  0.1764f,
     0.0771f, -0.0542f, -0.1885f, -0.2924f, -0.3676f, -0.4549f, -0.5139f, -0.5542f,
    -0.5743f, -0.5704f, -0.5542f, -0.5296f, -0.4898f, -0.4523f, -0.4174f, -0.3631f,
    -0.3032f, -0.2334f, -0.1725f, -0.1105f, -0.0252f,  0.0754f,  0.1795f,  0.2672f,
     0.3277f,  0.3700f,  0.4218f,  0.4668f,  0.4822f,  0.4427f,  0.3906f,  0.3399f,
     0.2869f,  0.2092f,  0.1146f,  0.0406f, -0.0079f, -0.0660f, -0.1107f, -0.1505f};

static float Enc_Corr(uint16_t raw)      // 返回电角度修正量(rad)
{
    float pos = (float)raw * (LUT_N / 4096.0f) - 0.5f;   // 格子中心在 i+0.5
    if (pos < 0.0f) pos += LUT_N;
    uint32_t i0 = (uint32_t)pos;
    float f = pos - (float)i0;
    uint32_t i1 = (i0 + 1U) % LUT_N;
    return enc_lut[i0] + f * (enc_lut[i1] - enc_lut[i0]);
}


// 放在定时器里面200us读取一次角度
void Loop_AngleRead(void){
    float mech;
    float elec;
    static float pll_accum_dt_s = 0.0f;
    HAL_StatusTypeDef i2c_status =
        AS5600_ReadMechanicalElectricalAngles(&raw_angle, &mech, &elec);
    float corr = Enc_Corr(raw_angle);
    loop_angle = mech - corr / AS5600_POLE_PAIRS;            // 机械角误差 = 电角度误差 / 极对数
    current_angle = FOC_WrapAngle(elec - FocElectricalOffset - corr);

    /* 200us 到来且拿到新的 I2C 角度值时，用矫正后的电角度更新 PLL */
    pll_accum_dt_s += FOC_ANGLE_UPDATE_DT_S;
    if (pll_accum_dt_s > FOC_PLL_MAX_DT_S) {
        pll_accum_dt_s = FOC_PLL_MAX_DT_S;
    }
    if (i2c_status == HAL_OK) {
        FOC_AnglePLL_Correct(&angle_pll, current_angle, pll_accum_dt_s);
        pll_accum_dt_s = 0.0f;
    }
    
    // AS5600_ReadMechanicalElectricalAngles(&raw_angle, &loop_angle, &current_angle);
    uint32_t now_us = Get_DWTTime();
    if (loop_speed_initialized == 0U) {
        loop_speed_last_angle = loop_angle;
        loop_speed_last_time_us = now_us;
        loop_speed_initialized = 1U;
    } else if (loop_angle != loop_speed_last_angle) {
        uint32_t dt_us = now_us - loop_speed_last_time_us;
        if (dt_us < LOOP_SPEED_MIN_DT_US) {
            dt_us = LOOP_SPEED_MIN_DT_US;
        } else if (dt_us > LOOP_SPEED_MAX_DT_US) {
            dt_us = LOOP_SPEED_MAX_DT_US;
        }

        float instant_speed =
            (loop_angle - loop_speed_last_angle) / ((float)dt_us * 0.000001f);
    
        loop_speed += LOOP_SPEED_FILTER_ALPHA * (instant_speed - loop_speed);
        loop_speed_last_angle = loop_angle;
        loop_speed_last_time_us = now_us;
    } else if ((uint32_t)(now_us - loop_speed_last_time_us) >
               LOOP_SPEED_ZERO_TIMEOUT_US) {
        loop_speed = 0.0f;
    }
    loop_speed = Filter_Speed(loop_speed);
    
}

/*********************带弱磁控制的电流电压环*********************/
uint8_t voltage_count = 0;
HAL_StatusTypeDef FOC_CurrentVoltage_Step(float theta, float id_target, float iq_target)
{
    Current_Data_t current;
    float i_alpha, i_beta, i_q, i_d;
    float uq_pi, ud_pi, uq_f, ud_f, u_alpha, u_beta;
    float duty_a, duty_b, duty_c;
    float bus_voltage = FocBusVoltage;
    static float ud_prev = 0.0f, uq_prev = 0.0f;
    /* 1. 读取三相电流，第三相由基尔霍夫电流定律得到 */
    if (Current_Read(&current) != HAL_OK) {
        uart_printf("read current fail\r\n");
    }
    test_ia = current.current_a;
    test_ib = current.current_b;
    test_ic = current.current_c;
    /* 2. 三相电流做克拉克变换得到 alpha/beta 电流 */
    FOC_Clarke(current.current_a, current.current_b, current.current_c, &i_alpha, &i_beta);
    /* 3. 用转子电角度做帕克变换得到 d/q 电流 */
    FOC_Park(i_alpha, i_beta, theta, &i_q, &i_d);
    voltage_count++;
    static float id_ref = 0.0f, iq_ref = 0.0f;
    if (voltage_count >= 10) {
        voltage_count=0;
        fw_step(iq_target, FOC_BUS_VOLTAGE_DEFAULT, ud_prev, uq_prev, &id_ref, &iq_ref);
    }
    /* 4. d/q 轴电流 PI 调节，输出 d/q 轴电压 */
    ud_pi = PID_Update(&FocPidD, i_d, id_ref);
    uq_pi = PID_Update(&FocPidQ, i_q, iq_ref);
    /*************************dq轴解耦和反电动势前馈************************/
    float omega_e = loop_speed * AS5600_POLE_PAIRS;
    ud_f = (float)(-omega_e*BLDC_LQ*i_q);
    uq_f = (float)(omega_e*BLDC_LD*i_d + omega_e*BLDC_PSI_F);
    float u_d = ud_pi + ud_f;
    float u_q = uq_pi + uq_f;
    float limit_ud,limit_uq;
    voltage_limit(FOC_BUS_VOLTAGE_DEFAULT, u_d, u_q, &limit_ud, &limit_uq);
    /*********************************************************************/
    ud_prev = limit_ud;
    uq_prev = limit_uq;
    /* 5. 反帕克变换得到 alpha/beta 电压 */
    FOC_RePark(limit_ud, limit_uq, theta, &u_alpha, &u_beta);

    /* 6. SVPWM 计算三相占空比 */
    FOC_SVPWM(u_alpha, u_beta, bus_voltage, &duty_a, &duty_b, &duty_c);
    /* 7. 将占空比写入 TIM1 三路比较寄存器 */
    FOC_ApplyDuty(duty_a, duty_b, duty_c);
    return HAL_OK;
}
/**************************************************************/

float position_target = 0.0f, iq_target, id_target = 0.0f, speed_target = 20.0f;
void FOC_Run(void)
{
    static uint8_t speed_fqe_count = 0;
    static uint8_t position_fqe_count = 0;
    if (FocReady == 0U) {
        return;
    }
    float pll_theta = FOC_AnglePLL_Predict(&angle_pll, FOC_CURRENT_DT_S);
    speed_fqe_count++;
    position_fqe_count++;
    if (foc_button == 1) {
        if (position_fqe_count >= 25) {
            position_fqe_count = 0;
            speed_target = FOC_PositionStep(loop_angle, position_target);
        }
        if (speed_fqe_count >= FOC_SPEED_DIV) {
            speed_fqe_count = 0;
            if (speed_obs_iq_count > 0U) {
                speed_obs_last_iq_avg = speed_obs_iq_sum / (float)speed_obs_iq_count;
                speed_obs_iq_sum = 0.0f;
                speed_obs_iq_count = 0U;
            }
            FOC_SpeedObs_Step(&speed_obs, loop_angle, speed_obs_last_iq_avg);
            loop_speed_obs = speed_obs.omega_hat;
            float speed_feedback = (speed_obs_use_button != 0U) ? loop_speed_obs : loop_speed;
            iq_target = FOC_SpeedSetp(speed_feedback, speed_target);
        }
        FOC_CurrentStep(pll_theta, id_target, iq_target);
    }
}

/***************************/


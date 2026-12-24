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
uint16_t raw_angle = 0;
uint8_t foc_button = 1;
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

float current_kp = 0.15f;
// 电流Iq PID
void FOC_IqPID(PID_Control_t *pid)
{
    pid->error = 0.0f;
    pid->last_error = 0.0f;
    pid->integral = 0.0f;
    pid->pid_kp = 1.7f;
    pid->pid_ki = 0.01f;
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
    pid->pid_kp = 1.7f;
    pid->pid_ki = 0.01f;
    pid->pid_kd = 0.0f;
    pid->output_max = 7.0f;
    pid->output_min = -7.0f;
}

// 位置PID
void FOC_PositionPID(PID_Control_t *pid){
    pid->error = 0.0f;
    pid->last_error = 0.0f;
    pid->integral = 0.0f;
    pid->pid_kp = 4.9f;
    pid->pid_ki = 1.1f;
    pid->pid_kd = 0.0f;
    pid->output_max = 60.0f;
    pid->output_min = -60.0f;
}
// 速度PID
void FOC_SpeedPID(PID_Control_t *pid){
    pid->error = 0.0f;
    pid->last_error = 0.0f;
    pid->integral = 0.0f;
    pid->pid_kp = 0.12f;
    pid->pid_ki = 0.016f;
    pid->pid_kd = 0.0f;
    pid->output_max = 10.0f;
    pid->output_min = -10.0f;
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
float test_id = 0,test_iq = 0;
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
    test_ia = current.current_a;
    test_ib = current.current_b;
    test_ic = current.current_c;
    /* 2. 三相电流做克拉克变换得到 alpha/beta 电流 */
    FOC_Clarke(current.current_a, current.current_b, current.current_c, &i_alpha, &i_beta);
    
    /****************************无感SMO观测器**************************/
    static float per_ua = 0,per_ub = 0;
    // SMO_Update(&test_smo, i_alpha, i_beta, per_ua, per_ub);
    // if (smo_button) {
    //     theta = test_smo.theta_hat;
    // }
    /*******************************************************************/
    /*****************************无感EKF观测器**************************/
    // EKF_Step(&test_ekf, per_ua, per_ub, i_alpha, i_beta);
    // if (ekf_button) {
    //     theta = test_ekf.x[3];
    // }
    /*******************************************************************/
    /* 3. 用转子电角度做帕克变换得到 d/q 电流 */
    FOC_Park(i_alpha, i_beta, theta, &i_q, &i_d);
    test_id = i_d;
    test_iq = i_q;
    /* 4. d/q 轴电流 PI 调节，输出 d/q 轴电压 */
    ud_pi = PID_Update(&FocPidD, i_d, id_target);
    uq_pi = PID_Update(&FocPidQ, i_q, iq_target);
    /*************************dq轴解耦和反电动势前馈************************/
    // ud_f = (float)(-current_angle*BLDC_LQ*i_q);
    // uq_f = (float)(current_angle*BLDC_LD*i_d + current_angle*BLDC_PSI_F);
    // float u_d = ud_pi + ud_f;
    // float u_q = uq_pi + uq_f;
    // if (u_d > 7.0f) u_d = 7.0f;
    // if (u_d < -7.0f) u_d = -7.0f;
    // if (u_q > 7.0f) u_q = 7.0f;
    // if (u_q < -7.0f) u_q = -7.0f;
    // test_ud = u_d;
    // test_uq = u_q;
    /*********************************************************************/
    /* 5. 反帕克变换得到 alpha/beta 电压 */
    FOC_RePark(ud_pi, uq_pi, theta, &u_alpha, &u_beta);
    per_ua = u_alpha;
    per_ub = u_beta;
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
    /* 1. 先关闭栅极驱动，避免上电瞬间输出不确定 */
    HAL_GPIO_WritePin(MOTOR_GATE_GPIO_Port, MOTOR_GATE_Pin, GPIO_PIN_RESET);
    HAL_Delay(10);

    /* 2. 三相占空比设为 50%，使线电压初始为零 */
    FOC_ApplyDuty(0.5f, 0.5f, 0.5f);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3);
    HAL_TIMEx_PWMN_Start(&htim1, TIM_CHANNEL_1);
    HAL_TIMEx_PWMN_Start(&htim1, TIM_CHANNEL_2);
    HAL_TIMEx_PWMN_Start(&htim1, TIM_CHANNEL_3);
    /* 3. PWM 稳定后使能 DRV8301 功率级 */
    HAL_Delay(20);
    HAL_GPIO_WritePin(MOTOR_GATE_GPIO_Port, MOTOR_GATE_Pin, GPIO_PIN_SET);
    HAL_Delay(50);

    /* 4. 固定电角度注入 d 轴电流，把转子拉到已知位置 */
    for (uint8_t i = 0; i<100; i++) {
        float u_alpha, u_beta;
        float duty_a, duty_b, duty_c;
        FOC_RePark(0.8f, 0.0f, 0.0f, &u_alpha, &u_beta);
        FOC_SVPWM(u_alpha, u_beta, FocBusVoltage, &duty_a, &duty_b, &duty_c);
        FOC_ApplyDuty(duty_a, duty_b, duty_c);
        HAL_Delay(20);
    }
    
    /* 5. 读取对齐后的电角度，计算后续运行使用的角度偏置 */
    AS5600_ReadMechanicalElectricalAngles(NULL, NULL, &FocElectricalOffset);
    FocElectricalOffset = FOC_WrapAngle(FocElectricalOffset);
    // 对齐老是不一样，直接给0.85,多次测量合适的结果
    FocElectricalOffset = 1.3770f;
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
    float elec;
    AS5600_ReadMechanicalElectricalAngles(&raw_angle, &loop_angle, &elec);
    float corr = Enc_Corr(raw_angle);
    loop_angle -= corr / 7.0f;                               // 机械角误差 = 电角度误差 / 极对数
    current_angle = FOC_WrapAngle(elec - FocElectricalOffset - corr);
    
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

float position_target, iq_target = 0.8f, id_target = 0.0f, speed_target = 30.0f;
void FOC_Run(void)
{
    static uint8_t speed_fqe_count = 0;
    static uint8_t position_fqe_count = 0;
    if (FocReady == 0U) {
        return;
    }
    speed_fqe_count++;
    position_fqe_count++;
    if (foc_button == 1) {
        // if (position_fqe_count >= 25) {
        //     position_fqe_count = 0;
        //     speed_target = FOC_PositionStep(loop_angle, position_target);
        // }
        // if (speed_fqe_count >= 5) {
        //     speed_fqe_count = 0;
        //     loop_speed = Filter_Speed(loop_speed);
        //     iq_target = FOC_SpeedSetp(loop_speed, speed_target);
        // }
        FOC_CurrentStep(current_angle, id_target, iq_target);   
    }
}

/***************************/


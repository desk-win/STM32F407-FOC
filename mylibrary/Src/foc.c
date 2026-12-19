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
#define FOC_BUS_VOLTAGE_DEFAULT 12.0f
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
static float FOC_WrapAngle(float angle)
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
    pid->pid_ki = 0.008f;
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
    pid->pid_ki = 0.008f;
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
    pid->pid_ki = 0.013f;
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

/*********************这是一段测试代码*******************/
#define LUT_N 64                       // 把一圈机械角分成 64 份（每份 5.6°）
static float s_sin[LUT_N], s_cos[LUT_N];   // 每个格子里累加 sin(err)、cos(err)
static uint32_t cnt[LUT_N];                // 每个格子累加了多少次
/*******************************************************/


/*******************无感SMO开关******************/
uint8_t smo_button = 0;
/************************************************/
/*******************无感EKF开关******************/
uint8_t ekf_button = 0;
/************************************************/
volatile uint8_t buffer_full = 0;

float test_iq = 0,test_id = 0;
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
    test_iq = i_q;
    test_id = i_d;
    /* 4. d/q 轴电流 PI 调节，输出 d/q 轴电压 */
    ud_pi = PID_Update(&FocPidD, i_d, id_target);
    uq_pi = PID_Update(&FocPidQ, i_q, iq_target);
    /*************************dq轴解耦和反电动势前馈************************/
    ud_f = (float)(-current_angle*BLDC_LQ*i_q);
    uq_f = (float)(current_angle*BLDC_LD*i_d + current_angle*BLDC_PSI_F);
    float u_d = ud_pi + ud_f;
    float u_q = uq_pi + uq_f;
    if (u_d > 5.0f) u_d = 5.0f;
    if (u_d < -5.0f) u_d = -5.0f;
    if (u_q > 5.0f) u_q = 5.0f;
    if (u_q < -5.0f) u_q = -5.0f;
    /*********************************************************************/
    /* 5. 反帕克变换得到 alpha/beta 电压 */
    FOC_RePark(u_d, u_q, theta, &u_alpha, &u_beta);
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
    -0.1994f, -0.2097f, -0.2114f, -0.2027f, -0.1809f, -0.1474f, -0.1147f, -0.0755f,
    -0.0243f,  0.0417f,  0.1066f,  0.1677f,  0.2293f,  0.2996f,  0.3701f,  0.4408f,
     0.4822f,  0.4996f,  0.5106f,  0.5155f,  0.4895f,  0.4187f,  0.3143f,  0.1904f,
     0.0544f, -0.1114f, -0.2741f, -0.4037f, -0.5095f, -0.6006f, -0.6669f, -0.7092f,
    -0.7226f, -0.7181f, -0.6975f, -0.6610f, -0.6034f, -0.5422f, -0.4777f, -0.3948f,
    -0.3034f, -0.2114f, -0.1207f, -0.0316f,  0.0628f,  0.1673f,  0.2666f,  0.3562f,
     0.4221f,  0.4640f,  0.5084f,  0.5480f,  0.5600f,  0.5311f,  0.4733f,  0.4009f,
     0.3239f,  0.2247f,  0.1160f,  0.0260f, -0.0374f, -0.0960f, -0.1435f, -0.1795f };

static float Enc_Corr(uint16_t raw)      // 返回电角度修正量(rad)
{
    float pos = (float)raw * (LUT_N / 4096.0f) - 0.5f;   // 格子中心在 i+0.5
    if (pos < 0.0f) pos += LUT_N;
    uint32_t i0 = (uint32_t)pos;
    float f = pos - (float)i0;
    uint32_t i1 = (i0 + 1U) % LUT_N;
    return enc_lut[i0] + f * (enc_lut[i1] - enc_lut[i0]);
}

/************************找零电角度偏置************************/
#define CAL_U_V       0.6f        // 开环电压
#define CAL_STEP_RAD  0.0056f     // 每次中断电角度增量(约 140 rad/s 电角速度),沿用你之前测试的值
#define CAL_HOLD_N    25000U      // 锁定 1 s(25 kHz)
#define CAL_ACCEL_N   25000U      // 加速 1 s
#define CAL_REVS      3           // 每个方向测几圈机械角
#define CAL_PP        7           // 极对数

volatile cal_state_t cal_state = CAL_OFF;
static int8_t   cal_dir;                 // +1 正转,-1 反转
static uint8_t  cal_pass;                // 0 正转,1 反转
static uint32_t cal_cnt, cal_n;
static float    cal_theta;               // 命令电角度
static float    cal_travel;              // 测量阶段已走过的电角度
static float    cal_S, cal_C;
float cal_err_f, cal_err_r;              // 两个方向的平均误差(rad)
float cal_r_f, cal_r_r;                  // 两个方向的锁定度,应 > 0.95
float cal_gamma, cal_delta, cal_result;  // 滞后角、偏置误差、建议的新偏置(rad)

void Calib_Start(void){
    cal_theta = 0.0f;
    cal_pass  = 0U;
    cal_dir   = +1;
    cal_cnt   = 0U;
    cal_state = CAL_HOLD;
}

static void Calib_Step(void)
{
    float u_alpha, u_beta, da, db, dc;
    float step = 0.0f;

    if (cal_state == CAL_DONE) {          // 结束,输出保持 50%
        FOC_ApplyDuty(0.5f, 0.5f, 0.5f);
        return;
    }

    switch (cal_state) {
    case CAL_HOLD:                        // 先把转子锁住,等它停稳
        if (++cal_cnt >= CAL_HOLD_N) { cal_cnt = 0U; cal_state = CAL_ACCEL; }
        break;

    case CAL_ACCEL:                       // 线性加速,避免失步
        step = CAL_STEP_RAD * (float)cal_cnt / (float)CAL_ACCEL_N;
        if (++cal_cnt >= CAL_ACCEL_N) {
            cal_cnt = 0U; cal_n = 0U; cal_travel = 0.0f; cal_S = 0.0f; cal_C = 0.0f;
            cal_state = CAL_MEAS;
        }
        break;

    case CAL_MEAS: {
        float err = current_angle - cal_theta;   // current_angle 已含 LUT 修正和当前偏置
        cal_S += sinf(err);
        cal_C += cosf(err);
        cal_n++;
        step = CAL_STEP_RAD;
        cal_travel += step;

        if (cal_travel >= (float)CAL_REVS * CAL_PP * FOC_TWO_PI) {
            float e = atan2f(cal_S, cal_C);
            float r = sqrtf(cal_S * cal_S + cal_C * cal_C) / (float)cal_n;
            if (cal_pass == 0U) {
                cal_err_f = e;  cal_r_f = r;
                cal_pass = 1U;  cal_dir = -1;           // 切到反转,先锁定
                cal_cnt = 0U;   cal_state = CAL_HOLD;
            } else {
                cal_err_r = e;  cal_r_r = r;

                /* Δ = 两个方向 err 的圆周平均,不依赖回绕方向 */
                float s = sinf(cal_err_f) + sinf(cal_err_r);
                float c = cosf(cal_err_f) + cosf(cal_err_r);
                cal_delta = atan2f(s, c);                       // ±π

                /* δ = 滞后角 = (err_r - err_f)/2,先回绕到 ±π */
                float g = cal_err_r - cal_err_f;
                g = atan2f(sinf(g), cosf(g));
                cal_gamma = 0.5f * g;

                cal_result = FOC_WrapAngle(FocElectricalOffset + cal_delta);
                cal_state = CAL_DONE;
            }
        }
        break;
    }
    default:
        break;
    }

    cal_theta = FOC_WrapAngle(cal_theta + (float)cal_dir * step);
    FOC_RePark(0.0f, (float)cal_dir * CAL_U_V, cal_theta, &u_alpha, &u_beta);   // 反转时 Uq 取负
    FOC_SVPWM(u_alpha, u_beta, FocBusVoltage, &da, &db, &dc);
    FOC_ApplyDuty(da, db, dc);
}
/*************************************************************/

// 放在定时器里面200us读取一次角度
void Loop_AngleRead(void){
    float elec;
    AS5600_ReadMechanicalElectricalAngles(&raw_angle, &loop_angle, &elec);
    float corr = Enc_Corr(raw_angle);
    loop_angle -= corr / 7.0f;                               // 机械角误差 = 电角度误差 / 极对数
    current_angle = FOC_WrapAngle(elec - FocElectricalOffset - corr);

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

/*************************这个也是测试代码***********************/
void Dump_EncErr(void)
{
    float ms = 0, mc = 0;

    // 先算整体平均误差（这是静态偏置 + 负载滞后）
    for (int i = 0; i < LUT_N; i++) { ms += s_sin[i]; mc += s_cos[i]; }
    float mean = atan2f(ms, mc);

    uart_printf("mean_deg=%.2f\r\n", mean * 57.2958f);

    for (int i = 0; i < LUT_N; i++) {
        if (cnt[i] == 0) { uart_printf("%d: empty\r\n", i); continue; }
        float err_i = atan2f(s_sin[i], s_cos[i]);
        float d = err_i - mean;                       // 相对平均值的偏差
        if (d >  3.14159f) d -= 6.28318f;
        if (d < -3.14159f) d += 6.28318f;
        float r = sqrtf(s_sin[i]*s_sin[i] + s_cos[i]*s_cos[i]) / cnt[i];
        uart_printf("%d: dev_deg=%.2f  r=%.3f  n=%lu\r\n",
                    i, d * 57.2958f, r, (unsigned long)cnt[i]);
    }
}
/**************************************************************/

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
    float id_ref = 0.0f, iq_ref = 0.0f;
    if (voltage_count >= 10) {
        voltage_count=0;
        fw_step(iq_target, 12.6f, ud_prev, uq_prev, &id_ref, &iq_ref);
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
    voltage_limit(12.6f, u_d, u_q, &limit_ud, &limit_uq);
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

float position_target, iq_target, speed_target = 40.0f;
void FOC_Run(void)
{
    // if (cal_state != CAL_OFF) {
    //     Calib_Step();
    //     return;
    // }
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
        if (speed_fqe_count >= 5) {
            speed_fqe_count = 0;
            loop_speed = Filter_Speed(loop_speed);
            iq_target = FOC_SpeedSetp(loop_speed, speed_target);
        }
        FOC_CurrentVoltage_Step(current_angle, 0.0f, iq_target);   
    }
}

/***************************/


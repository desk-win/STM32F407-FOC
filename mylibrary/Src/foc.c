#include "foc.h"
#include "as5600.h"
#include "current.h"
#include "drv8301.h"
#include "main.h"
#include "pid.h"
#include "stm32f4xx_hal.h"
#include "tim.h"
#include "usart.h"
#include <math.h>
#include <stddef.h>
#include <stdio.h>



#define SQRT3       1.7320508f
#define SQRT3OF3    0.577350f
#define SQRT3OF2    0.866025f        // 2分之根号3的值
#define TWO_THIRDS  0.6666667f
#define UDC         12.0f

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
void FOC_Park(float f_alpha, float f_beta, float theta,float *f_q, float *f_d){
    *f_q = f_alpha*cosf(theta) + f_beta*sinf(theta);
    *f_d = -f_alpha*sinf(theta) + f_beta*cosf(theta);
}

/**
*   @brief 对输入变量进行反帕克变换
*
*/
void FOC_RePark(float f_q, float f_d, float theta,float *f_alpha, float *f_beta){
    *f_alpha = f_q*cosf(theta) - f_d*sinf(theta);
    *f_beta = f_q*sinf(theta) + f_d*cosf(theta);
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
#define FOC_CURRENT_KP             0.30f
#define FOC_CURRENT_KI             0.02f
#define FOC_INTEGRAL_LIMIT_A       100.0f
#define FOC_VOLTAGE_LIMIT_V        1.50f
#define FOC_USE_VOLTAGE_TEST       1
#define FOC_TEST_UQ_V              0.80f

static PID_Control_t FocPidD;
static PID_Control_t FocPidQ;
static float FocElectricalOffset;
static uint8_t FocReady;

static float FOC_WrapAngle(float angle)
{
    angle = fmodf(angle, FOC_TWO_PI);
    if (angle < 0.0f) {
        angle += FOC_TWO_PI;
    }
    return angle;
}

static void FOC_PidReset(PID_Control_t *pid)
{
    pid->error = 0.0f;
    pid->last_error = 0.0f;
    pid->integral = 0.0f;
    pid->pid_kp = FOC_CURRENT_KP;
    pid->pid_ki = FOC_CURRENT_KI;
    pid->pid_kd = 0.0f;
    pid->integral_pole = FOC_INTEGRAL_LIMIT_A;
    pid->output_max = FOC_VOLTAGE_LIMIT_V;
    pid->output_min = -FOC_VOLTAGE_LIMIT_V;
}

static void FOC_ApplyDuty(float duty_a, float duty_b, float duty_c)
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

static HAL_StatusTypeDef FOC_CurrentStep(float theta, float id_target,
                                         float iq_target)
{
    Current_Data_t current;
    float i_alpha, i_beta, i_q, i_d;
    float u_q, u_d, u_alpha, u_beta;
    float duty_a, duty_b, duty_c;

    /* 1. 读取三相电流，第三相由基尔霍夫电流定律得到 */
    if (Current_Read(&current) != HAL_OK) {
        return HAL_ERROR;
    }

    /* 2. 三相电流做克拉克变换得到 alpha/beta 电流 */
    FOC_Clarke(current.current_a, current.current_b, current.current_c,
               &i_alpha, &i_beta);

    /* 3. 用转子电角度做帕克变换得到 d/q 电流 */
    FOC_Park(i_alpha, i_beta, theta, &i_q, &i_d);

    /* 4. d/q 轴电流 PI 调节，输出 d/q 轴电压 */
    u_d = PID_Update(&FocPidD, i_d, id_target);
    u_q = PID_Update(&FocPidQ, i_q, iq_target);
    /* 5. 反帕克变换得到 alpha/beta 电压 */
    FOC_RePark(u_q, u_d, theta, &u_alpha, &u_beta);

    /* 6. SVPWM 计算三相占空比 */
    FOC_SVPWM(u_alpha, u_beta, UDC, &duty_a, &duty_b, &duty_c);

    /* 7. 将占空比写入 TIM1 三路比较寄存器 */
    FOC_ApplyDuty(duty_a, duty_b, duty_c);
    return HAL_OK;
}












static void FOC_VoltageStep(float theta, float uq)
{
    float u_alpha, u_beta;
    float duty_a, duty_b, duty_c;

    /* 电压模式测试：q 轴电压固定，d 轴电压为零 */
    FOC_RePark(uq, 0.0f, theta, &u_alpha, &u_beta);
    FOC_SVPWM(u_alpha, u_beta, UDC, &duty_a, &duty_b, &duty_c);
    FOC_ApplyDuty(duty_a, duty_b, duty_c);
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

void FOC_Init(float bus_voltage)
{
    uint32_t start_tick;

    FocElectricalOffset = 0.0f;
    FocReady = 0U;
    FOC_PidReset(&FocPidD);
    FOC_PidReset(&FocPidQ);

    /* 1. 先关闭栅极驱动，避免上电瞬间输出不确定 */
    HAL_GPIO_WritePin(MOTOR_GATE_GPIO_Port, MOTOR_GATE_Pin, GPIO_PIN_RESET);
    HAL_Delay(10);

    /* 2. 三相占空比设为 50%，使线电压初始为零 */
    FOC_ApplyDuty(0.5f, 0.5f, 0.5f);
    if ((HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1) != HAL_OK) ||
        (HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2) != HAL_OK) ||
        (HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3) != HAL_OK) ||
        (HAL_TIMEx_PWMN_Start(&htim1, TIM_CHANNEL_1) != HAL_OK) ||
        (HAL_TIMEx_PWMN_Start(&htim1, TIM_CHANNEL_2) != HAL_OK) ||
        (HAL_TIMEx_PWMN_Start(&htim1, TIM_CHANNEL_3) != HAL_OK)) {
        return;
    }

    /* 3. PWM 稳定后使能 DRV8301 功率级 */
    HAL_Delay(20);
    HAL_GPIO_WritePin(MOTOR_GATE_GPIO_Port, MOTOR_GATE_Pin, GPIO_PIN_SET);
    HAL_Delay(50);

    /* 4. 固定电角度注入 d 轴电流，把转子拉到已知位置 */
    float u_alpha, u_beta;
    float duty_a, duty_b, duty_c;
    FOC_RePark(0.0f, 0.8f, 0.0f, &u_alpha, &u_beta);
    FOC_SVPWM(u_alpha, u_beta, UDC, &duty_a, &duty_b, &duty_c);
    FOC_ApplyDuty(duty_a, duty_b, duty_c);
    HAL_Delay(2000);

    /* 5. 读取对齐后的电角度，计算后续运行使用的角度偏置 */
    AS5600_ReadElectricalRadAngle(&FocElectricalOffset);
    FocElectricalOffset = FOC_WrapAngle(FocElectricalOffset);
    FocReady = 1U;
}

// 放在主循环里面1ms读取一次角度
float loop_angle = 0.0f;
void Loop_AngleRead(void){
    AS5600_ReadElectricalRadAngle(&loop_angle);
    loop_angle = FOC_WrapAngle(loop_angle-FocElectricalOffset);
}

void FOC_Run(float iq_target)
{
    static uint32_t last_tick = 0U;
    uint32_t now;
    float dt;
    const float open_loop_hz = 10.0f;
    const float open_loop_uq = 0.80f;

    if (FocReady == 0U) {
        return;
    }
    (void)iq_target;

    now = HAL_GetTick();
    if (last_tick == 0U) {
        last_tick = now;
        return;
    }
    dt = (float)(now - last_tick) * 0.001f;
    last_tick = now;
    // if (dt > 0.05f) {
    //     dt = 0.05f;
    // }

    /* 1. 按固定电频率生成开环电角度 */
    // theta += FOC_TWO_PI * open_loop_hz * dt;
    // if (theta > FOC_TWO_PI) {
    //     theta = theta - FOC_TWO_PI;
    // }
    
    /* 2. q 轴固定电压，d 轴电压为零 */
    FOC_VoltageStep(loop_angle, open_loop_uq);
    
}

/***************************/


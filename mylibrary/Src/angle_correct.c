#include "angle_correct.h"
#include "foc.h"
#include "usart.h"
#include <math.h>
#include <stdint.h>
#include "current.h"

#define FOC_BUS_VOLTAGE     12.6f
/*************************************************************
*   用来找到编码器偏移并矫正
*************************************************************/

#define LUT_N   64                          // 把一圈机械角分成64份
static float s_sin[LUT_N], s_cos[LUT_N];    // 每个格子里累加 sin(err)、cos(err)
static uint32_t cnt[LUT_N];                 // 每个格子累加了多少次
float angle_test_err;
uint8_t angle_err = 0,angle_err_done = 0;
float loganglebuf[4096];

/**
*   @brief 将这个函数代替FOC_Run放在中断中调用，检查角度偏差
*/
void Open_Loop_Test(void){
    if (foc_button == 1) {
        Current_Data_t current;
        Current_Read(&current);
        test_ia = current.current_a;
        test_ib = current.current_b;
        test_ic = current.current_c;
        static float theta_ramp = 0.0f;
        static uint32_t settle = 0;
        float u_alpha, u_beta;
        float duty_a, duty_b, duty_c;
        static uint32_t count = 0;

        float k = (count < 25000U) ? (float)count / 25000.0f : 1.0f;     // 1 s 内线性升速
        if (count < 100000U) count++;
        theta_ramp = FOC_WrapAngle(theta_ramp + 0.02f * k);

        FOC_RePark(0.0f, 2.0f, theta_ramp, &u_alpha, &u_beta); 

        angle_test_err = FOC_WrapAngle(current_angle - theta_ramp);
/**********************************************************************************************/
        if ((angle_err == 1) && (angle_err_done==0)) {
            static uint16_t log_index = 0;
            loganglebuf[log_index] = angle_test_err;
            log_index++;
            if (log_index >= 4096) {
                log_index = 0;
                angle_err = 0;
                angle_err_done = 1;
            }
        }
/***********************************************************************************************/
        if (settle < 75000U) {            // 前 2 s 让转子锁定，不统计
            settle++;
        } else {
            uint16_t bin = (uint32_t)raw_angle * LUT_N / 4096;
            s_sin[bin] += sinf(angle_test_err);
            s_cos[bin] += cosf(angle_test_err);
            cnt[bin]++;
        }
        FOC_SVPWM(u_alpha, u_beta, FOC_BUS_VOLTAGE, &duty_a, &duty_b, &duty_c);
        FOC_ApplyDuty(duty_a, duty_b, duty_c);
    }
}

// 数据分析
void Dump_EncErr(void){
    float e[LUT_N];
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


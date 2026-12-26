#ifndef __FOC_SMO_H
#define __FOC_SMO_H

#include <stdint.h>



typedef struct {
    float R, Ls, Ts;
    float h;            // 滑模增益
    float delta;        // 边界层宽度（抑制抖振）
    float ia_hat, ib_hat;
    float Va, Vb;       // 开关量
    float Ea, Eb;       // 滤波后反电动势
    float lpf_alpha;    // 低通系数
    // PLL
    float theta_hat, omega_hat, pll_int;
    float kp, ki;
} SMO_t;

extern SMO_t test_smo;
extern float smo_open_theta;
extern float test_emag;
extern float test_omega_ref;
extern volatile float open_setp;
extern volatile uint8_t log_arm, log_done;

#define LOG_N 2048
extern float logbuf[LOG_N][7];


void Smo_Init(SMO_t *s);
void SMO_Update(SMO_t *s, float ia, float ib, float ua, float ub);
void FOC_SmoControl(void);


#endif

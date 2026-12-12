#include "foc_smo.h"
#include <math.h>
#include "as5600.h"

SMO_t test_smo;

void Smo_Init(SMO_t *s){
    s->h = 2.0f;
    s->kp = 100.0f;
    s->ki = 2000.0f;
    s->Ts = 4e-5f;
    s->Ls = 0.0008f;
    s->lpf_alpha = 0.9f;        // 滤波器系数
    s->R = 3.5f;
    s->delta = 1.0f;
}

float smo_sign(float x, float d){
    if (x >  d) return  1.0f;
    if (x < -d) return -1.0f;
    return x / d;
}

void SMO_Update(SMO_t *s, float ia, float ib, float ua, float ub)
{
    // 电流误差
    float ea = s->ia_hat - ia;
    float eb = s->ib_hat - ib;

    // 滑模开关量
    s->Va = s->h * smo_sign(ea, s->delta);
    s->Vb = s->h * smo_sign(eb, s->delta);

    // 电流观测器离散递推（Ld=Lq，ωe项消失）
    float k1 = 1.0f - s->Ts * s->R / s->Ls;
    float k2 = s->Ts / s->Ls;
    s->ia_hat = k1 * s->ia_hat + k2 * (ua - s->Va);
    s->ib_hat = k1 * s->ib_hat + k2 * (ub - s->Vb);

    // 一阶低通：E(k) = E(k-1) + α(V − E(k-1))
    s->Ea += s->lpf_alpha * (s->Va - s->Ea);
    s->Eb += s->lpf_alpha * (s->Vb - s->Eb);

    // PLL：Eα=-K sinθ, Eβ=K cosθ
    //    err = -Eα·cosθ̂ - Eβ·sinθ̂ = K·sin(θ-θ̂)
    float err = -s->Ea * cosf(s->theta_hat) - s->Eb * sinf(s->theta_hat);  // 鉴相器
    // 建议除以 |E| 做归一化，使 PLL 带宽不随转速变化
    s->pll_int  += s->ki * err * s->Ts;             // 积分项
    s->omega_hat = s->kp * err + s->pll_int;      // 估计电角速度，当稳态时，此时err=0，角速度由积分项记住
    s->theta_hat += s->omega_hat * s->Ts;
    // θ̂ 归一到 [0, 2π)
    s->theta_hat = AS5600_WrapRadAngle(s->theta_hat);
}


#include "foc_ekf.h"
#include <math.h>
#include "string.h"

EKF_t test_ekf;

#define TS      (1.0f/25000.0f)         // 控制周期
#define RS      3.5f                    // 相电阻
#define LS      0.0008f                 // 相电感
#define PSIF    0.0036f                 // 磁链
#define TWO_PI  6.2831853f

/**
*   @brief 给误差协方差矩阵、过程噪声协方差矩阵、测量噪声协方差矩阵赋初始值
*
*/
void EKF_Init(EKF_t *e)
{
    memset(e, 0, sizeof(*e));
    for (int i = 0; i < 4; i++) e->P[i][i] = 1.0f;   // P0 对角阵，不用太精确
    e->Q[0] = 0.01f; e->Q[1] = 0.01f; e->Q[2] = 10.0f; e->Q[3] = 0.01f;  // PPT给的初值
    e->R[0] = 0.1f;  e->R[1] = 0.1f;
}

// C = A · B
void mat4_mul(const float A[4][4], const float B[4][4], float C[4][4])
{
    for (int i = 0; i < 4; i++) {
        for (int j = 0; j < 4; j++) {
            float sum = 0.0f;
            for (int k = 0; k < 4; k++) {
                sum += A[i][k] * B[k][j];
            }
            C[i][j] = sum;
        }
    }
}

// C = A · Bᵀ
// (Bᵀ)[k][j] = B[j][k]，所以直接交换 B 的下标即可，不用真的转置
void mat4_mul_transB(const float A[4][4], const float B[4][4], float C[4][4])
{
    for (int i = 0; i < 4; i++) {
        for (int j = 0; j < 4; j++) {
            float sum = 0.0f;
            for (int k = 0; k < 4; k++) {
                sum += A[i][k] * B[j][k];
            }
            C[i][j] = sum;
        }
    }
}

/**
*   @brief 更新步骤函数
*   u_a, u_b : 上一周期施加的电压 u_{k-1}
*   i_a, i_b : 本周期采样并做完 Clarke 变换的电流 z_k
*/
void EKF_Step(EKF_t *e, float u_a, float u_b, float i_a, float i_b)
{
    float ia = e->x[0], ib = e->x[1], we = e->x[2], th = e->x[3];
    float s = sinf(th), c = cosf(th);          // 用 x̂_{k-1} 处的 θ

    /* ---------- 1. 状态先验 x̂⁻ (非线性模型，前向欧拉) ---------- */
    float xp[4];
    xp[0] = ia + TS * (-RS/LS*ia + PSIF/LS*we*s + u_a/LS);
    xp[1] = ib + TS * (-RS/LS*ib - PSIF/LS*we*c + u_b/LS);
    xp[2] = we;
    xp[3] = th + TS * we;
    if (xp[3] >= TWO_PI) xp[3] -= TWO_PI;
    if (xp[3] <  0.0f)   xp[3] += TWO_PI;

    /* ---------- 2. 状态转移矩阵 Φ = I + Ts·F(x̂_{k-1}) (雅可比) ---------- */
    float a  = 1.0f - TS*RS/LS;
    float k1 = TS*PSIF/LS;
    float Phi[4][4] = {
        { a,    0,   k1*s,    k1*we*c },
        { 0,    a,  -k1*c,    k1*we*s },
        { 0,    0,   1,       0       },
        { 0,    0,   TS,      1       }
    };

    /* ---------- 3. 先验协方差 P⁻ = Φ P Φᵀ + Q ---------- */
    float tmp[4][4], Pm[4][4];
    mat4_mul(Phi, e->P, tmp);          // tmp = Φ·P
    mat4_mul_transB(tmp, Phi, Pm);     // Pm  = tmp·Φᵀ
    for (int i = 0; i < 4; i++) Pm[i][i] += e->Q[i];

    /* ---------- 4. 卡尔曼增益 K = P⁻Hᵀ (H P⁻ Hᵀ + R)⁻¹ ----------
       H = [1 0 0 0; 0 1 0 0]，所以:
       H P⁻ Hᵀ = P⁻ 左上角 2×2
       P⁻ Hᵀ   = P⁻ 的前两列 (4×2)
       不需要通用矩阵求逆，只要 2×2 解析求逆 */
    float S00 = Pm[0][0] + e->R[0], S01 = Pm[0][1];
    float S10 = Pm[1][0],           S11 = Pm[1][1] + e->R[1];
    float det = S00*S11 - S01*S10;
    float inv = 1.0f / det;
    float Si00 =  S11*inv, Si01 = -S01*inv;
    float Si10 = -S10*inv, Si11 =  S00*inv;

    float K[4][2];
    for (int i = 0; i < 4; i++) {
        K[i][0] = Pm[i][0]*Si00 + Pm[i][1]*Si10;
        K[i][1] = Pm[i][0]*Si01 + Pm[i][1]*Si11;
    }

    /* ---------- 5. 最优估计 x̂ = x̂⁻ + K (z - H x̂⁻) ---------- */
    float r0 = i_a - xp[0];            // 残差 (新息)
    float r1 = i_b - xp[1];
    for (int i = 0; i < 4; i++){
        e->x[i] = xp[i] + K[i][0]*r0 + K[i][1]*r1;
    }
    if (e->x[3] >= TWO_PI) e->x[3] -= TWO_PI;
    if (e->x[3] <  0.0f)   e->x[3] += TWO_PI;

    /* ---------- 6. 更新协方差 P = (I - K H) P⁻ ----------
       K·H 只有前两列非零，所以 (I-KH)P⁻ = P⁻ - K · (P⁻ 的前两行) */
    for (int i = 0; i < 4; i++){
        for (int j = 0; j < 4; j++){
            e->P[i][j] = Pm[i][j] - K[i][0]*Pm[0][j] - K[i][1]*Pm[1][j];
        } 
    }

}

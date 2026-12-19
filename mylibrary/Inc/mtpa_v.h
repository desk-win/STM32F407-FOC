#ifndef __MTPA_V_H
#define __MTPA_V_H


#include <stdint.h>


typedef struct {
    float Ld, Lq;           // d、q 轴电感 (H)
    float psi_f;            // 永磁磁链 (Wb)
    float I_max;            // 允许的最大电流幅值 (A)
    float id_demag_limit;   // 防退磁的 id 下限（负值），实际中应随温度调整
} MotorParam;

typedef struct {
    float Kp, Ki;           // 电压环 PI 参数（单位：A/V、A/(V*s)）
    float Ts;               // 控制周期 (s)
    float margin;           // 电压裕量系数，例如 0.95，见 fw_step 第 1 步
    float lpf_alpha;        // 电压幅值低通滤波系数 (0~1)，越小越平滑
    /* 状态量（需要初始化为 0） */
    float u_mag_filt;       // 滤波后的电压指令幅值
    float integ;            // 积分项，范围 [0, -id_min]，0 表示不弱磁
} FwCtrl;

void MTPA_Init(void);
void fw_step(float iq_cmd, float Vdc, float ud_prev, float uq_prev, float *id_ref, float *iq_ref);
void voltage_limit(float Vdc, float ud_raw, float uq_raw, float *ud_out, float *uq_out);

#endif

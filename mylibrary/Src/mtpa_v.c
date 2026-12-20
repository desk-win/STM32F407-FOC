#include "mtpa_v.h"
#include <math.h>
#include "foc.h"


MotorParam test_m;
FwCtrl test_fw;
void MTPA_Init(void){
    test_m.Ld = BLDC_LD;
    test_m.Lq = BLDC_LQ;
    test_m.psi_f = BLDC_PSI_F;
    test_m.I_max = 2.0f;
    test_m.id_demag_limit = -1.6f;

    test_fw.Kp = 0.0f;
    test_fw.Ki = 40.0f;               // 电压环 PI 参数（单位：A/V、A/(V*s)）
    test_fw.Ts = 4e-4f;               // 控制周期 (s)
    test_fw.margin = 0.95f;           // 电压裕量系数，例如 0.95，见 fw_step 第 1 步
    test_fw.lpf_alpha = 0.0125f;        // 电压幅值低通滤波系数 (0~1)，越小越平滑
    /* 状态量（需要初始化为 0） */
    test_fw.u_mag_filt = 0.0f;       // 滤波后的电压指令幅值
    test_fw.integ = 0.0f;            // 积分项，范围 [0, -id_min]，0 表示不弱磁
}

// 限幅函数
float sat(float x, float lo, float hi){
    return (x < lo) ? lo : ((x > hi) ? hi : x);
}

/*
 * MTPA：由 iq 求最优 id，即前面推导的式(3)
 *   id = psi_f / (2(Lq-Ld)) - sqrt( (psi_f / (2(Lq-Ld)))^2 + iq^2 )
 * 表贴式电机 Ld == Lq 时，MTPA 就是 id = 0
 */
float id_mtpa(float iq){
    float dL = test_m.Lq - test_m.Ld;
    if (fabsf(dL) < 1e-9f) {
        return 0.0f;
    }
    float a = test_m.psi_f / (2.0f * dL);
    return a - sqrtf(a * a + iq * iq);
}


/*
 * 输入：
 *   iq_cmd              转速环给出的 q 轴电流指令（代表转矩需求）
 *   Vdc                 实测母线电压
 *   ud_prev, uq_prev    电流环上一周期输出的电压指令（有一拍延迟，属正常现象）
 * 输出：
 *   id_ref, iq_ref      送给电流环的电流指令
 */
void fw_step(float iq_cmd, float Vdc, float ud_prev, float uq_prev, float *id_ref, float *iq_ref)
{
    /* ---- 第 1 步：计算电压上限 ----
     * SVPWM 线性区最大相电压幅值 Umax = Vdc / sqrt(3)。
     * 必须用实测 Vdc，电池电压、负载变化都会让它波动。
     * 弱磁环的触发阈值 U_lim 取 Umax 的 margin 倍（如 95%），
     * 留出余量给电流环动态调节，否则电压一旦顶死，电流环就失去控制能力。
     * 注意：电流环自身的电压限幅应取 Umax 本身，比 U_lim 略大，
     *       这样弱磁环才能在电流环饱和之前"看见"电压逼近上限。
     */
    float U_max = Vdc * 0.57735027f;          // Vdc / sqrt(3)
    float U_lim = test_fw.margin * U_max;

    /* ---- 第 2 步：取电流环输出的电压指令幅值，并滤波 ----
     * 这个幅值就是"当前工况下实际需要多少电压"。
     * 低通滤波是为了避免 PWM 噪声和电流纹波直接进入弱磁环引起抖动。
     */
    float u_mag = sqrtf(ud_prev * ud_prev + uq_prev * uq_prev);
    test_fw.u_mag_filt += test_fw.lpf_alpha * (u_mag - test_fw.u_mag_filt);

    /* ---- 第 3 步：计算电压误差 ----
     * err > 0 表示电压指令超过了上限，需要弱磁；
     * err < 0 表示还有电压余量，可以减小弱磁深度。
     */
    float err = test_fw.u_mag_filt - U_lim;

    /* ---- 第 4 步：PI 调节，输出负的 id 修正量 ----
     * id 的最负值受两个限制：电流上限 I_max 和防退磁限制 id_demag_limit，
     * 取更严格（绝对值更小）的那个。
     */
    float id_min   = fmaxf(-test_m.I_max, test_m.id_demag_limit);   // 负值
    float id_range = -id_min;                               // 正值

    /* 积分项被限制在 [0, id_range]：
     *   下限 0 ：电压有余量时积分器退回 0，自动退出弱磁
     *   上限    ：到达 id 允许的最负值后不再累积（抗积分饱和 anti-windup）
     */
    test_fw.integ += test_fw.Ki * err * test_fw.Ts;
    test_fw.integ  = sat(test_fw.integ, 0.0f, id_range);

    /* PI 输出取负号：误差为正（电压超限）-> 修正量为负（id 更负）。
     * 再限制在 [-id_range, 0]，保证弱磁只会让 id 往负方向走。
     */
    float delta_id = -(test_fw.Kp * err + test_fw.integ);
    delta_id = sat(delta_id, -id_range, 0.0f);

    /* ---- 第 5 步：合成 d 轴电流指令 ----
     * 不弱磁时（delta_id = 0）：id_ref 就是 MTPA 的结果，保证基速以下效率最优。
     * 弱磁时：在 MTPA 基础上叠加负的修正量。
     * 这里的 MTPA 用 iq_cmd 计算，也可以改成查表。
     */
    float id_ref_raw = id_mtpa(iq_cmd) + delta_id;
    *id_ref = sat(id_ref_raw, id_min, 0.0f);

    /* ---- 第 6 步：按电流圆动态限制 q 轴电流 ----
     * id 用掉了一部分电流容量，iq 能用的上限随之下降：
     *   iq_max = sqrt(I_max^2 - id^2)
     * 这正是"弱磁区转矩自动下降"的来源：转速越高 -> id 越负 -> iq_max 越小。
     */
    float iq_max = sqrtf(fmaxf(test_m.I_max * test_m.I_max - (*id_ref) * (*id_ref), 0.0f));
    *iq_ref = sat(iq_cmd, -iq_max, iq_max);

    /* ---- 说明：深度弱磁（MTPV 区）----
     * 如果 id 已经到达 id_min，积分器已饱和，而电压仍然超限，
     * 说明单靠加大弱磁电流已经不够，必须同时减小 iq 来降低电压需求。
     * 简单做法：当 integ 触顶且 err > 0 时，再用一个小积分器额外压低 iq_max；
     * 完整做法是在 MTPV 曲线上直接计算 (id, iq)，这里从略。
     */
}

/*
 * 电流环 PI 输出 ud_raw、uq_raw 后，要把电压矢量限制在 Umax 内。
 * 采用 d 轴优先：先保证 ud（弱磁电流能打进去），剩余电压再给 uq。
 * 如果 d 轴电压得不到保证，弱磁会失效，控制可能发散。
 */
void voltage_limit(float Vdc, float ud_raw, float uq_raw,
                   float *ud_out, float *uq_out)
{
    float U_max = Vdc * 0.57735027f;
    float ud = sat(ud_raw, -U_max, U_max);
    float uq_lim = sqrtf(fmaxf(U_max * U_max - ud * ud, 0.0f));
    float uq = sat(uq_raw, -uq_lim, uq_lim);
    *ud_out = ud;
    *uq_out = uq;
    /* 若发生限幅，电流环的积分器要做抗饱和处理，
     * 否则退出弱磁时会出现明显的电流冲击。 */
}




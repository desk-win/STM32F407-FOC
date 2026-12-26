#include "foc_smo.h"
#include <math.h>
#include <stdint.h>
#include "as5600.h"
#include "current.h"
#include "foc.h"
#include "adc2_monitor.h"
#include "pid.h"
#include "led.h"

SMO_t test_smo;
static PID_Control_t FocPidD;
static PID_Control_t FocPidQ;
float smo_open_theta;
volatile uint8_t SmoReady = 0;

#define I_START      1.0f        // IF 阶段 id 电流，按你实际值填
#define SPD_DIV      25          // 25kHz / 25 = 1kHz 速度环
#define ID_RAMP_TIME 0.3f        // id 斜坡时间 s
#define E_OK_MIN     0.15f       // |E| 低于此值认为观测不可信，按实测调
#define OMEGA_MAX    400.0f      // 超速保护 rad/s

#define OPEN_STEP    0.008f
#define OPEN_OMEGA   (OPEN_STEP * 25000.0f)    // 跟步进联动，不再写死

// 给速度给定加斜坡
#define SPD_FS      (25000.0f / SPD_DIV)     // 速度环频率 1 kHz
#define OMEGA_SLEW  1500.0f                  // rad/s²，先取 3000
static const float step = OMEGA_SLEW / SPD_FS;

float volatile open_setp;

float test_emag;
float test_omega_ref;

typedef enum {
    MODE_IF,            // IF拖动
    MODE_SMO            // 滑模模式
} Mode_t;

static Mode_t mode = MODE_IF;
static float id_ref = I_START, iq_ref = 0.0f;
static float omega_f = 0.0f, omega_ref = 0.0f, omega_cmd = 0.0f;
static uint8_t spd_cnt = 0;
static PID_Control_t SpeedPid;

// 电流Iq PID
void SMO_IqPID(PID_Control_t *pid)
{
    pid->error = 0.0f;
    pid->last_error = 0.0f;
    pid->integral = 0.0f;
    pid->pid_kp = 1.2f;
    pid->pid_ki = 8.0f;
    pid->pid_kd = 0.0f;
    pid->output_max = 7.0f;
    pid->output_min = -7.0f;
}
// 电流Id PID
void SMO_IdPID(PID_Control_t *pid)
{
    pid->error = 0.0f;
    pid->last_error = 0.0f;
    pid->integral = 0.0f;
    pid->pid_kp = 1.2f;
    pid->pid_ki = 8.0f;
    pid->pid_kd = 0.0f;
    pid->output_max = 7.0f;
    pid->output_min = -7.0f;
}

// 速度PID
void SMO_SpeedPID(PID_Control_t *pid){
    pid->error = 0.0f;
    pid->last_error = 0.0f;
    pid->integral = 0.0f;
    pid->pid_kp = 0.005f;
    pid->pid_ki = 0.3f;
    pid->pid_kd = 0.0f;
    pid->output_max = 1.5f;
    pid->output_min = -1.5f;
}

void Smo_Init(SMO_t *s){
    s->h = 2.0f;
    s->kp = 240.0f;
    s->ki = 22500.0f;
    s->Ts = 4e-5f;
    s->Ls = 0.0008f;
    s->lpf_alpha = 0.02f;        // 滤波器系数
    s->R = 3.5f;
    s->delta = 0.2f;
    SMO_IqPID(&FocPidQ);
    SMO_IdPID(&FocPidD);
    SMO_SpeedPID(&SpeedPid);
    SmoReady = 1;
}

static inline float wrap_pi(float x)
{
    while (x >  3.14159265f) x -= 6.2831853f;
    while (x < -3.14159265f) x += 6.2831853f;
    return x;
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

    // 反电动势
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
    float mag = sqrtf(s->Ea*s->Ea + s->Eb*s->Eb);                     // 归一化，让err和K解耦
    err = (err / fmaxf(mag, 0.05f));
    s->pll_int  += s->ki * err * s->Ts;             // 积分项
    s->omega_hat = s->kp * err + s->pll_int;      // 估计电角速度，当稳态时，此时err=0，角速度由积分项记住
    s->theta_hat += s->omega_hat * s->Ts;
    // θ̂ 归一到 [0, 2π)
    s->theta_hat = AS5600_WrapRadAngle(s->theta_hat);
}


float logbuf[LOG_N][7];
static uint16_t log_i = 0, log_div = 0, log_n_div = 25;   // 5→5kHz，25→1kHz
volatile uint8_t log_arm = 0, log_done = 0;             // arm=1开始录制，done=1录制结束

void FOC_SmoControl(void){
    if (SmoReady == 0U) {
        return;
    }
    Current_Data_t current;
    float i_alpha, i_beta, i_q, i_d;
    float uq_pi, ud_pi, u_alpha, u_beta;
    float duty_a, duty_b, duty_c;
    float bus_voltage = monitor_data.bus_voltage;
    static float open_theta = 0;
    float theta;
    Current_Read(&current);
    test_ia = current.current_a;
    test_ib = current.current_b;
    test_ic = current.current_c;
    /* 2. 三相电流做克拉克变换得到 alpha/beta 电流 */
    FOC_Clarke(current.current_a, current.current_b, current.current_c, &i_alpha, &i_beta);
    open_theta = FOC_WrapAngle(open_theta + OPEN_STEP);
    smo_open_theta = open_theta;
    /****************************无感SMO观测器**************************/
    static float per_ua = 0,per_ub = 0;
    SMO_Update(&test_smo, i_alpha, i_beta, per_ua, per_ub);
    float E_mag = sqrtf(test_smo.Ea*test_smo.Ea + test_smo.Eb*test_smo.Eb);
    test_emag = E_mag;
    omega_f += 0.0075f * (test_smo.omega_hat - omega_f);   // 速度反馈低通，约30Hz

    if (mode == MODE_IF) {
        theta  = open_theta;
        id_ref = I_START;
        iq_ref = 0.0f;
        omega_cmd = omega_f;                              // 一直跟随，切换时是当前速度
        // 切换条件：按键 + 观测器自洽（只用SMO内部信息）
        if (E_mag > E_OK_MIN
            && fabsf(test_smo.omega_hat - OPEN_OMEGA) < 20.0f     // ω̂ 与拖动速度一致
            && fabsf(wrap_pi(test_smo.theta_hat - open_theta)) < 0.8f) {
            SpeedPid.integral = 0.6f * I_START;           // 约等于拖动时的有效转矩电流，见下
            iq_ref = 0.6f * I_START;
            omega_ref = OPEN_OMEGA;
            open_setp = OPEN_OMEGA;
            omega_cmd = open_setp;
            spd_cnt = 0;
            mode = MODE_SMO;
            Led_ON();
        }
    } else {
        theta = test_smo.theta_hat;

        id_ref -= I_START / (ID_RAMP_TIME * 25000.0f);
        if (id_ref < 0.0f) id_ref = 0.0f;

        if (++spd_cnt >= SPD_DIV) {                       // 1kHz 速度环
            spd_cnt = 0;
            omega_cmd = open_setp;
            if (omega_cmd - omega_ref >  step){
                omega_ref += step;
            }else if (omega_cmd - omega_ref < -step){
                omega_ref -= step;
            }else{
                omega_ref  = omega_cmd;
            }                                    
            iq_ref = PID_Update(&SpeedPid, omega_f, omega_ref);
        }

        // 保护：只用SMO自身信息
        if (E_mag < E_OK_MIN * 0.5f || fabsf(test_smo.omega_hat) > OMEGA_MAX) {
            mode = MODE_IF;        // 或者直接关输出，看你的需求
            smo_button = 0;
        }
    }
    /*******************************************************************/
    /* 3. 用转子电角度做帕克变换得到 d/q 电流 */
    FOC_Park(i_alpha, i_beta, theta, &i_q, &i_d);
    if (log_arm && !log_done) {
        if (++log_div >= log_n_div) {
            log_div = 0;
            logbuf[log_i][0] = test_smo.theta_hat;
            logbuf[log_i][1] = current_angle;        // 控制环里一直用的那个电角度变量
            logbuf[log_i][2] = test_smo.omega_hat;
            logbuf[log_i][3] = omega_ref;
            logbuf[log_i][4] = iq_ref;
            logbuf[log_i][5] = i_q;
            logbuf[log_i][6] = i_d;
            if (++log_i >= LOG_N) { log_done = 1; log_arm = 0; }
        }
    }
    /* 4. d/q 轴电流 PI 调节，输出 d/q 轴电压 */
    ud_pi = PID_Update(&FocPidD, i_d, id_ref);
    uq_pi = PID_Update(&FocPidQ, i_q, iq_ref);
    /* 5. 反帕克变换得到 alpha/beta 电压 */

    FOC_RePark(ud_pi, uq_pi, theta, &u_alpha, &u_beta);
    per_ua = u_alpha;
    per_ub = u_beta;
    /* 6. SVPWM 计算三相占空比 */
    FOC_SVPWM(u_alpha, u_beta, bus_voltage, &duty_a, &duty_b, &duty_c);
    /* 7. 将占空比写入 TIM1 三路比较寄存器 */
    FOC_ApplyDuty(duty_a, duty_b, duty_c);
}






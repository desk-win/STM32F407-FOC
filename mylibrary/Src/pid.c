#include "pid.h"
#include <stddef.h>
#include <stdint.h>
#include "dwt.h"

void PID_Reset(PID_Control_t *pid){
    pid->error = 0.0f;
    pid->last_error = 0.0f;
    pid->integral = 0.0f;
    pid->now_tick = 0.0f;
    pid->last_tick = 0.0f;
    pid->output_max = 0.0f;
    pid->output_min = 0.0f;
}

float PID_Update(PID_Control_t *pid, float now_data, float target){
    float out_put;
    float dt = 0.0f;
    if (pid == NULL) {
        return 0.0f;
    }
    pid->now_tick = Get_DWTTime();
    // 如果是第一次调用，只记录初始值然后返回，防止初始值为0产生巨大误差
    if (pid->time_initialized == 0) {
        pid->last_tick = pid->now_tick;
        pid->time_initialized = 1;
        pid->last_error = pid->error;
        return pid->pid_kp * pid->error;
    }
    dt = (pid->now_tick - pid->last_tick) * 1e-6f;
    // 时间限幅，防止由于阻塞导致的巨大时间差
    if (dt >= 0.5f) {
        dt = 0.5f;
    }

    pid->error = target - now_data;
    float original_output = pid->pid_kp*pid->error +
                            pid->pid_kd*(pid->error - pid->last_error)/dt +
                            pid->pid_ki*pid->integral;

    if (original_output >= pid->output_max) {
        out_put = pid->output_max;
        if (pid->pid_ki == 0.0f) {
            pid->integral = 0.0f;
        } else if (pid->error < 0.0f) {
            pid->integral += pid->error * dt;
        }
    } else if (original_output <= pid->output_min) {
        out_put = pid->output_min;
        if (pid->pid_ki == 0.0f) {
            pid->integral = 0.0f;
        } else if (pid->error > 0.0f) {
            pid->integral += pid->error * dt;
        }
    } else {
        out_put = original_output;
        if (pid->pid_ki == 0.0f) {
            pid->integral = 0.0f;
        } else {
            pid->integral += pid->error * dt;
        }
    }
    pid->last_error = pid->error;
    pid->last_tick = pid->now_tick;
    return out_put;
}

#ifndef __PID_H
#define __PID_H

#include <stdint.h>

typedef struct{
    float pid_kp;
    float pid_ki;
    float pid_kd;
    float error;
    float last_error;
    float integral;
    uint32_t now_tick;
    uint32_t last_tick;
    float output_max;
    float output_min;
    uint8_t time_initialized;           // 判断是否第一次执行
} PID_Control_t;

void PID_Reset(PID_Control_t *pid);
float PID_Update(PID_Control_t *pid, float now_data, float target);

#endif

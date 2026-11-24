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
    float integral_pole;
    float output_max;
    float output_min;

} PID_Control_t;

float PID_Update(PID_Control_t *pid, float now_data, float target);

#endif

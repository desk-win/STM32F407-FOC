#include "pid.h"
#include <stddef.h>



float PID_Update(PID_Control_t *pid, float now_data, float target){
    float out_put;

    if (pid == NULL) {
        return 0.0f;
    }

    pid->error = target - now_data;
    pid->integral += pid->error;
    if (pid->integral >= pid->integral_pole) {
        pid->integral = pid->integral_pole;
    }else if (pid->integral <= -pid->integral_pole) {
        pid->integral = -pid->integral_pole;
    }
    out_put = pid->pid_kp*pid->error +
              pid->pid_kd*(pid->error - pid->last_error) +
              pid->pid_ki*pid->integral;
    pid->last_error = pid->error;
    if (out_put >= pid->output_max) {
        out_put = pid->output_max;
    }else if (out_put <= pid->output_min) {
        out_put = pid->output_min;
    }
    return out_put;
}

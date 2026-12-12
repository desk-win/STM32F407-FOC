#ifndef __FOC_EKF_H
#define __FOC_EKF_H

#include <stdint.h>
#include <stdio.h>

typedef struct {
    float x[4];       // [i_alpha, i_beta, we, theta]
    float P[4][4];    // 误差协方差
    float Q[4];       // 对角线: 过程噪声
    float R[2];       // 对角线: 测量噪声
} EKF_t;

extern EKF_t test_ekf;

void EKF_Init(EKF_t *e);
void EKF_Step(EKF_t *e, float u_a, float u_b, float i_a, float i_b);

#endif

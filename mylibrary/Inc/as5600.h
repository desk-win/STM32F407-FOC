#ifndef __AS5600_H
#define __AS5600_H

#include "i2c.h"

#define AS5600_I2C_ADDRESS      (0x36U << 1)
#define AS5600_RAW_ANGLE_REG    0x0CU
#define AS5600_POLE_PAIRS       7.0f    /* 电机极对数 */
#define AS5600_ANGLE_DIRECTION  1.0f    /* 角度方向：正转为 1，反转为 -1 */
#define AS5600_ELECTRICAL_OFFSET_RAD 0.0f /* 电角度零点偏移，单位 rad */

HAL_StatusTypeDef AS5600_Init(void);
HAL_StatusTypeDef AS5600_ReadRawAngle(uint16_t *raw_angle);
HAL_StatusTypeDef AS5600_ReadAngle(float *angle_deg);
HAL_StatusTypeDef AS5600_ReadRadAngle(float *angle_deg);
/* 读取连续机械弧度，可超过 2*pi，也可小于 0 */
HAL_StatusTypeDef AS5600_ReadContinuousRadAngle(float *angle_rad);
/* 非阻塞请求电角度：立即返回最近结果，并由 I2C 中断刷新 */
HAL_StatusTypeDef AS5600_ReadElectricalRadAngle(volatile float *angle_rad);
/* 一次读取同时得到连续机械弧度和电角度 */
HAL_StatusTypeDef AS5600_ReadMechanicalElectricalAngles(float *mechanical_rad,
                                                        float *electrical_rad);

void AS5600_GetElectricalRadAngle(float *angle_rad);
// 总线死锁恢复
HAL_StatusTypeDef AS5600_BusRecover(void);

#endif

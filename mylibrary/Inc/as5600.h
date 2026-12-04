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
/* 非阻塞读取原始角度、多圈机械角度和电角度，并由 I2C 中断刷新 */
HAL_StatusTypeDef AS5600_ReadMechanicalElectricalAngles(uint16_t *raw_angle,
                                                        volatile float *mechanical_rad,
                                                        volatile float *electrical_rad);
float AS5600_UpdateAngleTracking(uint16_t raw_angle);
int16_t AS5600_GetAngleDelta(uint16_t raw_angle, uint16_t last_raw_angle);
float Filter_Speed(float speed);

void AS5600_GetElectricalRadAngle(float *angle_rad);
// 总线死锁恢复
HAL_StatusTypeDef AS5600_BusRecover(void);
float AS5600_WrapRadAngle(float angle);

#endif

#include "as5600.h"
#include "stm32f4xx_hal_def.h"
#include <math.h>
#include <stddef.h>

#define AS5600_STATUS_REG       0x0BU
#define AS5600_I2C_TIMEOUT      100U
#define AS5600_ANGLE_COUNTS     4096.0f
#define PI                      3.1415926f
#define TWO_PI                  (2.0f * PI)

/* 保存上一次原始角度，用于跨 0/4095 边界计算角度增量 */
static uint16_t as5600_last_raw_angle;
/* 多圈累计机械角度，单位 rad，不限制在 0~2*pi */
static float as5600_continuous_rad;
/* 标记累计角度是否已经初始化 */
static uint8_t as5600_angle_initialized;

/* 将角度归一化到 [0, 2*pi) */
static float AS5600_WrapRadAngle(float angle)
{
    angle = fmodf(angle, TWO_PI);
    if (angle < 0.0f) angle += TWO_PI;
    return angle;
}

/* 以当前原始角度作为多圈角度累计的起点 */
static void AS5600_ResetAngleTracking(uint16_t raw_angle)
{
    as5600_last_raw_angle = raw_angle;
    as5600_continuous_rad = AS5600_WrapRadAngle(
        AS5600_ANGLE_DIRECTION * (float)raw_angle * TWO_PI / AS5600_ANGLE_COUNTS);
    as5600_angle_initialized = 1U;
}

/* 计算相邻两次原始角度的带符号增量，并处理 0/4095 边界 */
static int16_t AS5600_GetAngleDelta(uint16_t raw_angle, uint16_t last_raw_angle)
{
    int32_t delta = (int32_t)raw_angle - (int32_t)last_raw_angle;

    if (delta > 2048)
    {
        delta -= 4096;
    }
    else if (delta < -2048)
    {
        delta += 4096;
    }

    return (int16_t)delta;
}

/* 根据最新原始角度更新多圈机械角度 */
static float AS5600_UpdateAngleTracking(uint16_t raw_angle)
{
    int16_t delta;

    if (as5600_angle_initialized == 0U)
    {
        AS5600_ResetAngleTracking(raw_angle);
        return as5600_continuous_rad;
    }

    delta = AS5600_GetAngleDelta(raw_angle, as5600_last_raw_angle);
    as5600_continuous_rad += AS5600_ANGLE_DIRECTION *
                             (float)delta * TWO_PI / AS5600_ANGLE_COUNTS;
    as5600_last_raw_angle = raw_angle;
    return as5600_continuous_rad;
}

HAL_StatusTypeDef AS5600_Init(void)
{
    uint8_t status;
    uint16_t raw_angle;
    HAL_StatusTypeDef result;

    result=HAL_I2C_IsDeviceReady(&hi2c1,AS5600_I2C_ADDRESS,3,AS5600_I2C_TIMEOUT);
    if(result!=HAL_OK)return result;

    result=HAL_I2C_Mem_Read(&hi2c1,AS5600_I2C_ADDRESS,AS5600_STATUS_REG,
                            I2C_MEMADD_SIZE_8BIT,&status,1,AS5600_I2C_TIMEOUT);
    if(result!=HAL_OK)return result;

    result=AS5600_ReadRawAngle(&raw_angle);
    if(result==HAL_OK)
    {
        /* 每次初始化都以当前位置重新建立多圈角度基准 */
        AS5600_ResetAngleTracking(raw_angle);
    }
    return result;
}

HAL_StatusTypeDef AS5600_ReadRawAngle(uint16_t *raw_angle)
{
    uint8_t data[2];
    HAL_StatusTypeDef result;

    if(raw_angle==NULL)return HAL_ERROR;

    result=HAL_I2C_Mem_Read(&hi2c1,AS5600_I2C_ADDRESS,AS5600_RAW_ANGLE_REG,
                            I2C_MEMADD_SIZE_8BIT,data,sizeof(data),AS5600_I2C_TIMEOUT);
    if(result==HAL_OK)
    {
        *raw_angle=(uint16_t)((data[0]<<8)|data[1]);
        /* 所有原始角度读取都同步更新多圈累计状态 */
        AS5600_UpdateAngleTracking(*raw_angle);
    }
    return result;
}


/**
*   @brief 获取角度制角度
*
*/
HAL_StatusTypeDef AS5600_ReadAngle(float *angle_deg)
{
    uint16_t raw_angle;
    HAL_StatusTypeDef result;

    if(angle_deg==NULL)return HAL_ERROR;

    result=AS5600_ReadRawAngle(&raw_angle);
    if(result==HAL_OK)*angle_deg=(float)raw_angle*360.0f/AS5600_ANGLE_COUNTS;
    return result;
}

HAL_StatusTypeDef AS5600_ReadMechanicalElectricalAngles(float *mechanical_rad,
                                                        float *electrical_rad)
{
    uint16_t raw_angle;
    float single_turn_rad;
    float electrical;
    HAL_StatusTypeDef result;

    /* 两个输出指针不能同时为空 */
    if ((mechanical_rad == NULL) && (electrical_rad == NULL))
    {
        return HAL_ERROR;
    }

    /* 读取单圈原始角度，同时更新多圈累计角度 */
    result = AS5600_ReadRawAngle(&raw_angle);
    if (result != HAL_OK)
    {
        return result;
    }

    /* 将 0~4095 的原始角度转换为单圈机械角度 */
    single_turn_rad = AS5600_ANGLE_DIRECTION *
                      (float)raw_angle * TWO_PI / AS5600_ANGLE_COUNTS;

    /* 输出多圈连续机械角度 */
    if (mechanical_rad != NULL)
    {
        *mechanical_rad = as5600_continuous_rad;
    }

    /* 机械角度乘以极对数得到电角度，并归一化到 [0, 2*pi) */
    if (electrical_rad != NULL)
    {
        electrical = single_turn_rad * AS5600_POLE_PAIRS +
                     AS5600_ELECTRICAL_OFFSET_RAD;
        *electrical_rad = AS5600_WrapRadAngle(electrical);
    }

    return HAL_OK;
}

HAL_StatusTypeDef AS5600_ReadContinuousRadAngle(float *angle_rad)
{
    /* 只读取连续机械弧度 */
    return AS5600_ReadMechanicalElectricalAngles(angle_rad, NULL);
}

HAL_StatusTypeDef AS5600_ReadElectricalRadAngle(float *angle_rad)
{
    /* 只读取电角度 */
    return AS5600_ReadMechanicalElectricalAngles(NULL, angle_rad);
}

// 获取弧度制角度
HAL_StatusTypeDef AS5600_ReadRadAngle(float *angle_deg){
    float angle;
    HAL_StatusTypeDef result;
    if(angle_deg==NULL)return HAL_ERROR;
    result = AS5600_ReadAngle(&angle);
    if(result==HAL_OK){
        *angle_deg = (angle/360.0f)*2*PI;
    }
    return result;
}


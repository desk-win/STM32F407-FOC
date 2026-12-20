#include "as5600.h"
#include "foc.h"
#include "stm32f4xx_hal_def.h"
#include "tim.h"
#include "usart.h"
#include <math.h>
#include <stddef.h>
#include <stdint.h>

#define AS5600_STATUS_REG       0x0BU
#define AS5600_CONF_REG         0x07U
#define AS5600_CONF_SF_MASK     0x0100U
#define AS5600_CONF_SF_2X       0x0100U
#define AS5600_I2C_TIMEOUT      1000U
#define AS5600_ANGLE_COUNTS     4096.0f
#define PI                      3.1415926f
#define TWO_PI                  (2.0f * PI)

/* 保存上一次原始角度，用于跨 0/4095 边界计算角度增量 */
static uint16_t as5600_last_raw_angle;
/* 多圈累计机械角度，单位 rad，不限制在 0~2*pi */
static float as5600_continuous_rad;
/* 标记累计角度是否已经初始化 */
static uint8_t as5600_angle_initialized;

/* 异步角度读取状态 */
static uint8_t as5600_raw_angle_data[2];
static volatile uint16_t as5600_raw_angle;
static volatile float as5600_electrical_rad;
static volatile uint8_t as5600_i2c_busy;

/* 将角度归一化到 [0, 2*pi) */
float AS5600_WrapRadAngle(float angle)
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
int16_t AS5600_GetAngleDelta(uint16_t raw_angle, uint16_t last_raw_angle)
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
float AS5600_UpdateAngleTracking(uint16_t raw_angle)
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

/* 原始角度换算为电角度 */
float AS5600_RawToElectricalRad(uint16_t raw_angle)
{
    float single_turn_rad = AS5600_ANGLE_DIRECTION *
                            (float)raw_angle * TWO_PI / AS5600_ANGLE_COUNTS;

    return AS5600_WrapRadAngle(single_turn_rad * AS5600_POLE_PAIRS +
                               AS5600_ELECTRICAL_OFFSET_RAD);
}
/**
*   @brief AS5600初始化
*
*/
HAL_StatusTypeDef AS5600_Init(void)
{
    uint8_t status;
    uint8_t conf[2];
    uint16_t raw_angle;
    HAL_StatusTypeDef result;

    as5600_i2c_busy = 0U;
    result=HAL_I2C_IsDeviceReady(&hi2c1,AS5600_I2C_ADDRESS,3,AS5600_I2C_TIMEOUT);
    if(result!=HAL_OK){
        uart_printf("fail in 1\r\n");
    }

    result=HAL_I2C_Mem_Read(&hi2c1,AS5600_I2C_ADDRESS,AS5600_STATUS_REG,
                            I2C_MEMADD_SIZE_8BIT,&status,1,AS5600_I2C_TIMEOUT);
    if(result!=HAL_OK){
        uart_printf("fail in 2\r\n");
    }

    result=HAL_I2C_Mem_Read(&hi2c1,AS5600_I2C_ADDRESS,AS5600_CONF_REG,
                            I2C_MEMADD_SIZE_8BIT,conf,sizeof(conf),AS5600_I2C_TIMEOUT);
    if(result==HAL_OK)
    {
        conf[0]=(uint8_t)((conf[0] & ~(AS5600_CONF_SF_MASK >> 8)) |
                          (AS5600_CONF_SF_2X >> 8));
        result=HAL_I2C_Mem_Write(&hi2c1,AS5600_I2C_ADDRESS,AS5600_CONF_REG,
                                 I2C_MEMADD_SIZE_8BIT,conf,sizeof(conf),AS5600_I2C_TIMEOUT);
    }
    if(result!=HAL_OK){
        uart_printf("fail in conf\r\n");
        return result;
    }

    result=AS5600_ReadRawAngle(&raw_angle);
    if(result==HAL_OK)
    {
        /* 每次初始化都以当前位置重新建立多圈角度基准 */
        AS5600_ResetAngleTracking(raw_angle);
        as5600_raw_angle = raw_angle;
        as5600_electrical_rad = AS5600_RawToElectricalRad(raw_angle);
    }else { 
        uart_printf("fail in 3\r\n");
    }
    return result;
}

/**
*   @brief 直接得到的原始角度数据
*
*/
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
        as5600_raw_angle = *raw_angle;
        as5600_electrical_rad = AS5600_RawToElectricalRad(*raw_angle);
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

/**
*   @brief 同时获取电角度、多圈机械角度、原始角度值
*
*/
HAL_StatusTypeDef AS5600_ReadMechanicalElectricalAngles(uint16_t *raw_angle,
                                                        volatile float *mechanical_rad,
                                                        volatile float *electrical_rad)
{
    uint32_t primask;
    HAL_StatusTypeDef result;

    if ((raw_angle == NULL) && (mechanical_rad == NULL) && (electrical_rad == NULL))
    {
        return HAL_ERROR;
    }

    primask = __get_PRIMASK();
    __disable_irq();
    if (raw_angle != NULL) {
        *raw_angle = as5600_raw_angle;
    }
    if (mechanical_rad != NULL) {
        *mechanical_rad = as5600_continuous_rad;
    }
    if (electrical_rad != NULL) {
        *electrical_rad = as5600_electrical_rad;
    }
    __set_PRIMASK(primask);

    if (as5600_i2c_busy) return HAL_BUSY;

    as5600_i2c_busy = 1U;
    result = HAL_I2C_Mem_Read_IT(&hi2c1, AS5600_I2C_ADDRESS, AS5600_RAW_ANGLE_REG,
                                 I2C_MEMADD_SIZE_8BIT, as5600_raw_angle_data,
                                 sizeof(as5600_raw_angle_data));
    if (result != HAL_OK)
    {
        as5600_i2c_busy = 0U;
    }
    return result;
}

/* I2C 读取完成后统一更新原始值、多圈机械角度和电角度。 */
void HAL_I2C_MemRxCpltCallback(I2C_HandleTypeDef *hi2c)
{
    uint16_t raw_angle;

    if ((hi2c->Instance != I2C1) || (as5600_i2c_busy == 0U)) return;

    raw_angle = (uint16_t)(((uint16_t)as5600_raw_angle_data[0] << 8) |
                            as5600_raw_angle_data[1]);
    as5600_raw_angle = raw_angle;
    AS5600_UpdateAngleTracking(raw_angle);
    as5600_electrical_rad = AS5600_RawToElectricalRad(raw_angle);
    as5600_i2c_busy = 0U;
}

/* I2C 异常时释放忙标志，下一次定时器中断会自动重试。 */
void HAL_I2C_ErrorCallback(I2C_HandleTypeDef *hi2c)
{
    if (hi2c->Instance == I2C1)
    {
        as5600_i2c_busy = 0U;
    }
}

/* TIM2 每 200us 请求一次角度更新，不等待 I2C 完成。 */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM2)
    {
        Loop_AngleRead();
    }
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

/**
*   @brief 速度滑动滤波测速窗口
*
*/
#define FILTER_N    20                      // 窗口大小
float Filter_Window[FILTER_N];             // 滑动滤波窗口
float Filter_Speed(float speed){
    static uint8_t index = 0;
    static float sum = 0.0f;

    sum -= Filter_Window[index];   // 减去最老的值
    Filter_Window[index] = speed;
    sum += speed;                  // 加上新值

    if (++index >= FILTER_N) index = 0;
    return (sum / FILTER_N);
}


/*******************I2C总线死锁恢复*******************/
#define AS5600_BUS_DELAY_US             10U
#define AS5600_BUS_RECOVERY_PERIOD_MS   50U

#define AS5600_SCL_GPIO_PORT            GPIOB
#define AS5600_SCL_PIN                  GPIO_PIN_6
#define AS5600_SDA_GPIO_PORT            GPIOB
#define AS5600_SDA_PIN                  GPIO_PIN_7

static uint32_t as5600_last_recovery_tick;
static uint8_t as5600_recovery_started;

static void AS5600_DelayUs(uint32_t delay_us)
{
    uint32_t start;
    uint32_t cycles;
    uint32_t cycles_per_us;

    if (delay_us == 0U) return;

    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

    cycles_per_us = SystemCoreClock / 1000000U;
    cycles = delay_us * cycles_per_us;
    start = DWT->CYCCNT;

    while ((uint32_t)(DWT->CYCCNT - start) < cycles)
    {
    }
}

uint8_t AS5600_RecoveryAllowed(void)
{
    uint32_t now = HAL_GetTick();

    if ((as5600_recovery_started == 0U) ||
        ((uint32_t)(now - as5600_last_recovery_tick) >=
         AS5600_BUS_RECOVERY_PERIOD_MS))
    {
        as5600_recovery_started = 1U;
        as5600_last_recovery_tick = now;
        return 1U;
    }

    return 0U;
}

static void AS5600_BusGpioInit(void)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};

    __HAL_RCC_GPIOB_CLK_ENABLE();

    /* Set output latch high before changing the pins to open-drain. */
    HAL_GPIO_WritePin(AS5600_SCL_GPIO_PORT,
                      AS5600_SCL_PIN | AS5600_SDA_PIN,
                      GPIO_PIN_SET);

    GPIO_InitStruct.Pin = AS5600_SCL_PIN | AS5600_SDA_PIN;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_OD;
    GPIO_InitStruct.Pull = GPIO_PULLUP;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);
}

HAL_StatusTypeDef AS5600_BusRecover(void){
    HAL_StatusTypeDef result;
    HAL_StatusTypeDef reinit_result;
    uint8_t i;

    result = HAL_I2C_DeInit(&hi2c1);
    if (result != HAL_OK) return result;

    AS5600_BusGpioInit();
    HAL_GPIO_WritePin(AS5600_SDA_GPIO_PORT, AS5600_SDA_PIN, GPIO_PIN_SET);
    AS5600_DelayUs(AS5600_BUS_DELAY_US);

    if (HAL_GPIO_ReadPin(AS5600_SCL_GPIO_PORT, AS5600_SCL_PIN) != GPIO_PIN_SET)
    {
        result = HAL_TIMEOUT;
    }
    else
    {
        /* Nine clocks let a slave release SDA after an interrupted byte. */
        for (i = 0U; i < 9U; i++)
        {
            HAL_GPIO_WritePin(AS5600_SCL_GPIO_PORT, AS5600_SCL_PIN, GPIO_PIN_RESET);
            AS5600_DelayUs(AS5600_BUS_DELAY_US);

            HAL_GPIO_WritePin(AS5600_SCL_GPIO_PORT, AS5600_SCL_PIN, GPIO_PIN_SET);
            AS5600_DelayUs(AS5600_BUS_DELAY_US);

            if (HAL_GPIO_ReadPin(AS5600_SCL_GPIO_PORT, AS5600_SCL_PIN) != GPIO_PIN_SET)
            {
                result = HAL_TIMEOUT;
                break;
            }
        }

        if (result == HAL_OK)
        {
            /* STOP: SCL low, SDA low, SCL high, SDA high. */
            HAL_GPIO_WritePin(AS5600_SCL_GPIO_PORT, AS5600_SCL_PIN, GPIO_PIN_RESET);
            AS5600_DelayUs(AS5600_BUS_DELAY_US);

            HAL_GPIO_WritePin(AS5600_SDA_GPIO_PORT, AS5600_SDA_PIN, GPIO_PIN_RESET);
            AS5600_DelayUs(AS5600_BUS_DELAY_US);

            HAL_GPIO_WritePin(AS5600_SCL_GPIO_PORT, AS5600_SCL_PIN, GPIO_PIN_SET);
            AS5600_DelayUs(AS5600_BUS_DELAY_US);

            HAL_GPIO_WritePin(AS5600_SDA_GPIO_PORT, AS5600_SDA_PIN, GPIO_PIN_SET);
            AS5600_DelayUs(AS5600_BUS_DELAY_US);

            if ((HAL_GPIO_ReadPin(AS5600_SCL_GPIO_PORT,AS5600_SCL_PIN) != GPIO_PIN_SET) ||
                (HAL_GPIO_ReadPin(AS5600_SDA_GPIO_PORT, AS5600_SDA_PIN) != GPIO_PIN_SET))
            {
                result = HAL_ERROR;
            }
        }
    }

    /* Always restore PB6/PB7 to I2C1 alternate-function mode. */
    HAL_GPIO_WritePin(AS5600_SCL_GPIO_PORT, AS5600_SCL_PIN | AS5600_SDA_PIN, GPIO_PIN_SET);

    reinit_result = HAL_I2C_Init(&hi2c1);
    if (reinit_result != HAL_OK) return reinit_result;

    return result;
}




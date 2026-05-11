/**
  ******************************************************************************
  * @file    gyro_only_heading.h
  * @brief   纯陀螺仪航向计算器头文件
  ******************************************************************************
  */

#ifndef __GYRO_ONLY_HEADING_H
#define __GYRO_ONLY_HEADING_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stdbool.h>

/* 纯陀螺仪航向计算器状态 */
typedef enum {
    GYRO_HEADING_STATE_IDLE = 0,      // 空闲/未初始化
    GYRO_HEADING_STATE_READY,         // 就绪
    GYRO_HEADING_STATE_CALIBRATING,   // 校准中
    GYRO_HEADING_STATE_ERROR          // 错误
} GyroOnlyHeadingState_t;

/* 配置参数 */
typedef struct {
    float dt;                    // 时间间隔 (秒)
    float gyro_scale;            // 陀螺仪比例因子调整
    uint8_t enable_calibration;  // 是否启用校准
} GyroOnlyHeadingConfig_t;

/* 纯陀螺仪航向计算器状态结构体 */
typedef struct {
    GyroOnlyHeadingState_t state;        // 状态
    GyroOnlyHeadingConfig_t config;      // 配置
    
    float heading_absolute;      // 绝对航向 (0-360度)
    float heading_relative;      // 相对航向 (-180到+180度)
    float reference_heading;     // 参考零点航向
    uint8_t reference_set;       // 参考零点是否已设置
    
    float gyro_z;                // 当前Z轴角速度 (deg/s)
    float gyro_bias;             // 陀螺仪零偏 (deg/s)
    uint8_t calibrated;          // 是否已校准
    uint32_t timestamp;          // 时间戳 (ms)
    
    // ★ 新增：中断标记系统 - 解决I2C总线竞争问题 ★
    volatile uint8_t tick_flag;  // TIM6中断设置的标记，主循环读取后清零
    volatile uint32_t tick_count; // 中断计数（用于计算实际dt）
} GyroOnlyHeading_t;

/* 函数声明 */

/**
  * @brief  初始化纯陀螺仪航向计算器
  * @retval None
  */
void GyroOnlyHeading_Init(void);

/**
  * @brief  校准陀螺仪零偏
  * @param  sample_count: 采样点数
  * @retval None
  */
void GyroOnlyHeading_Calibrate(uint16_t sample_count);

/**
  * @brief  更新航向计算（纯陀螺仪积分）
  * @param  dt: 时间间隔 (秒)
  * @retval 1:成功，0:失败
  */
uint8_t GyroOnlyHeading_Update(float dt);

/**
  * @brief  ★ 新增：TIM6中断服务函数（仅设置标记，不做I2C操作）
  *         在 HAL_TIM_PeriodElapsedCallback 中调用
  * @retval None
  */
void GyroOnlyHeading_TimerTick(void);

/**
  * @brief  ★ 新增：主循环中处理陀螺仪积分（读取I2C + 积分）
  *         在主循环中定期调用（例如每10ms或每20ms）
  * @retval 1:成功，0:失败
  */
uint8_t GyroOnlyHeading_Process(void);

/**
  * @brief  设置当前航向为参考零点
  * @retval None
  */
void GyroOnlyHeading_SetReference(void);

/**
  * @brief  清除参考零点
  * @retval None
  */
void GyroOnlyHeading_ClearReference(void);

/**
  * @brief  获取绝对航向
  * @retval 绝对航向 (0-360度)
  */
float GyroOnlyHeading_GetAbsoluteHeading(void);

/**
  * @brief  获取相对航向
  * @retval 相对航向 (-180到+180度)
  */
float GyroOnlyHeading_GetRelativeHeading(void);

/**
  * @brief  设置陀螺仪比例因子
  * @param  scale: 比例因子 (默认1.0)
  * @retval None
  */
void GyroOnlyHeading_SetGyroScale(float scale);

/**
  * @brief  获取陀螺仪比例因子
  * @retval 比例因子
  */
float GyroOnlyHeading_GetGyroScale(void);

/**
  * @brief  获取陀螺仪零偏
  * @retval 零偏值 (deg/s)
  */
float GyroOnlyHeading_GetGyroBias(void);

/**
  * @brief  获取航向计算器状态
  * @retval 状态结构体指针
  */
GyroOnlyHeading_t* GyroOnlyHeading_GetState(void);

/**
  * @brief  重置航向为指定值
  * @param  heading: 新的航向值 (度)
  * @retval None
  */
void GyroOnlyHeading_ResetHeading(float heading);

#ifdef __cplusplus
}
#endif

#endif /* __GYRO_ONLY_HEADING_H */

/**
  ******************************************************************************
  * @file    gyro_only_heading.c
  * @brief   纯陀螺仪航向计算器 - 基于陀螺仪积分，无磁力计干扰
  *
  * 设计说明：
  * - TIM6中断（10ms）只设置 tick_flag，不做I2C操作
  * - 主循环中调用 GyroOnlyHeading_Process() 读取I2C并积分
  * - 避免I2C总线竞争导致的数据错误
  ******************************************************************************
  */

#include "gyro_only_heading.h"
#include "mpu9250.h"
#include "positioning.h"
#include <math.h>
#include <string.h>
#include <stdio.h>

/* 静态全局变量 */
static GyroOnlyHeading_t g_gyro_heading = {0};

/* 私有函数声明 */
static float NormalizeAngle360(float angle);
static float NormalizeAngle180(float angle);

/**
  * @brief  初始化纯陀螺仪航向计算器
  * @retval None
  */
void GyroOnlyHeading_Init(void)
{
    // 初始化结构体
    memset(&g_gyro_heading, 0, sizeof(g_gyro_heading));
    
    // 默认配置
    g_gyro_heading.config.dt = 0.01f;           // 10ms
    g_gyro_heading.config.gyro_scale = 1.0f;    // 比例因子调整
    g_gyro_heading.config.enable_calibration = 1;
    
    g_gyro_heading.state = GYRO_HEADING_STATE_IDLE;
    g_gyro_heading.reference_set = 0;
    g_gyro_heading.reference_heading = 0.0f;
    
    // 初始化中断标记
    g_gyro_heading.tick_flag = 0;
    g_gyro_heading.tick_count = 0;
    
    printf("GyroOnlyHeading: initialized\n");
}

/**
  * @brief  校准陀螺仪零偏（简单稳定版）
  * @param  sample_count: 采样点数
  * @retval None
  */
void GyroOnlyHeading_Calibrate(uint16_t sample_count)
{
    if (sample_count == 0) sample_count = 100;  // 增加采样数提高精度
    
    float gz_sum = 0;
    uint16_t valid_samples = 0;
    MPU9250_Data mpu_data;
    uint32_t last_sample = HAL_GetTick();
    uint16_t samples_done = 0;
    
    printf("GyroOnlyHeading: calibrating (samples=%d)...\n", sample_count);
    
    // 非阻塞采样：每次调用只读一次，间隔10ms
    while (samples_done < sample_count) {
        if (HAL_GetTick() - last_sample >= 10) {
            last_sample = HAL_GetTick();
            if (MPU9250_ReadData(&mpu_data) == MPU9250_OK) {
                // 剔除异常值（超过±5 deg/s的视为异常）
                if (fabsf(mpu_data.gz) < 5.0f) {
                    gz_sum += mpu_data.gz;
                    valid_samples++;
                }
            }
            samples_done++;
        }
    }
    
    if (valid_samples > 0) {
        g_gyro_heading.gyro_bias = gz_sum / valid_samples;
    } else {
        g_gyro_heading.gyro_bias = 0.0f;
    }
    g_gyro_heading.calibrated = 1;
    
    printf("GyroOnlyHeading: calibrated, bias=%.3f deg/s (valid=%d/%d)\n", 
           g_gyro_heading.gyro_bias, valid_samples, sample_count);
}

/**
  * @brief  TIM6中断服务函数（仅设置标记，不做I2C操作）
  *         在 HAL_TIM_PeriodElapsedCallback 中调用
  * @retval None
  */
void GyroOnlyHeading_TimerTick(void)
{
    // ★ 关键：中断中只设置标记，不做任何I2C操作
    // I2C操作在主循环中完成，避免总线竞争
    g_gyro_heading.tick_flag = 1;
    g_gyro_heading.tick_count++;
}

/**
  * @brief  主循环中处理陀螺仪积分（读取I2C + 积分）
  *         在主循环中定期调用（例如每10ms或每20ms）
  * @retval 1:成功，0:失败
  */
uint8_t GyroOnlyHeading_Process(void)
{
    // 检查是否有TIM6中断标记
    if (!g_gyro_heading.tick_flag) {
        return 0;  // 没有新数据，跳过
    }
    g_gyro_heading.tick_flag = 0;  // 清除标记
    
    // 计算实际时间间隔（基于tick_count变化）
    static uint32_t last_tick_count = 0;
    uint32_t current_tick_count = g_gyro_heading.tick_count;
    uint32_t tick_diff = current_tick_count - last_tick_count;
    last_tick_count = current_tick_count;
    
    // 计算dt：每个tick=10ms
    float dt = tick_diff * 0.01f;
    if (dt < 0.001f || dt > 0.5f) {
        dt = 0.01f;  // 异常保护
    }
    g_gyro_heading.config.dt = dt;
    
    // ★ 在主循环中安全地读取I2C（无中断竞争）
    MPU9250_Data mpu_data;
    MPU9250_Error err = MPU9250_ReadData(&mpu_data);
    
    if (err != MPU9250_OK) {
        return 0;  // I2C读取失败，跳过本次积分
    }
    
    // 获取陀螺仪Z轴角速度
    float gyro_z = mpu_data.gz;  // deg/s
    
    // 应用校准（如果已校准）
    if (g_gyro_heading.calibrated) {
        gyro_z -= g_gyro_heading.gyro_bias;
    }
    
    // 应用比例因子调整
    gyro_z *= g_gyro_heading.config.gyro_scale;
    
    // ★ 关键修正：MPU9250陀螺仪Z轴使用右手定则（逆时针为正）
    //   但安卓端航向约定是"往右转（顺时针）为正"
    //   因此需要取反以匹配安卓端行为
    float heading_change = -gyro_z * dt;
    
    if (g_gyro_heading.state == GYRO_HEADING_STATE_IDLE) {
        // 首次初始化，设为0度
        g_gyro_heading.heading_absolute = 0.0f;
        g_gyro_heading.state = GYRO_HEADING_STATE_READY;
        printf("GyroOnlyHeading: initialized to 0.0 deg\n");
    } else {
        // 陀螺仪积分（已取反，顺时针为正）
        g_gyro_heading.heading_absolute += heading_change;
        g_gyro_heading.heading_absolute = NormalizeAngle360(g_gyro_heading.heading_absolute);
    }
    
    // 计算相对航向
    if (g_gyro_heading.reference_set) {
        g_gyro_heading.heading_relative = g_gyro_heading.heading_absolute - g_gyro_heading.reference_heading;
        g_gyro_heading.heading_relative = NormalizeAngle180(g_gyro_heading.heading_relative);
    } else {
        g_gyro_heading.heading_relative = 0.0f;
    }
    
    // 更新状态
    g_gyro_heading.gyro_z = gyro_z;
    g_gyro_heading.timestamp = HAL_GetTick();
    
    return 1;
}

/**
  * @brief  更新航向计算（纯陀螺仪积分）
  *         ★ 注意：此函数内部调用I2C，不应在中断中调用 ★
  *         建议使用 GyroOnlyHeading_Process() 替代
  * @param  dt: 时间间隔 (秒)
  * @retval 1:成功，0:失败
  */
uint8_t GyroOnlyHeading_Update(float dt)
{
    static uint32_t last_update = 0;
    uint32_t now = HAL_GetTick();
    
    // 更新实际dt
    if (last_update > 0) {
        dt = (now - last_update) / 1000.0f;
    }
    if (dt < 0.001f || dt > 0.1f) {
        dt = 0.01f;
    }
    
    g_gyro_heading.config.dt = dt;
    
    // 读取陀螺仪数据（I2C操作！不能在中断中调用）
    MPU9250_Data mpu_data;
    MPU9250_Error err = MPU9250_ReadData(&mpu_data);
    
    if (err != MPU9250_OK) {
        return 0;
    }
    
    // 获取陀螺仪Z轴角速度
    float gyro_z = mpu_data.gz;  // deg/s
    
    // 应用校准（如果已校准）
    if (g_gyro_heading.calibrated) {
        gyro_z -= g_gyro_heading.gyro_bias;
    }
    
    // 应用比例因子调整
    gyro_z *= g_gyro_heading.config.gyro_scale;
    
    // ★ 关键修正：MPU9250陀螺仪Z轴使用右手定则（逆时针为正）
    //   但安卓端航向约定是"往右转（顺时针）为正"
    //   因此需要取反以匹配安卓端行为
    float heading_change = -gyro_z * dt;
    
    if (g_gyro_heading.state == GYRO_HEADING_STATE_IDLE) {
        // 首次初始化，设为0度
        g_gyro_heading.heading_absolute = 0.0f;
        g_gyro_heading.state = GYRO_HEADING_STATE_READY;
        printf("GyroOnlyHeading: initialized to 0.0 deg\n");
    } else {
        // 陀螺仪积分（已取反，顺时针为正）
        g_gyro_heading.heading_absolute += heading_change;
        g_gyro_heading.heading_absolute = NormalizeAngle360(g_gyro_heading.heading_absolute);
    }
    
    // 计算相对航向
    if (g_gyro_heading.reference_set) {
        g_gyro_heading.heading_relative = g_gyro_heading.heading_absolute - g_gyro_heading.reference_heading;
        g_gyro_heading.heading_relative = NormalizeAngle180(g_gyro_heading.heading_relative);
    } else {
        g_gyro_heading.heading_relative = 0.0f;
    }
    
    // 更新状态
    g_gyro_heading.gyro_z = gyro_z;
    g_gyro_heading.timestamp = now;
    last_update = now;
    
    return 1;
}

/**
  * @brief  设置当前航向为参考零点
  * @retval None
  */
void GyroOnlyHeading_SetReference(void)
{
    g_gyro_heading.reference_heading = g_gyro_heading.heading_absolute;
    g_gyro_heading.reference_set = 1;
    g_gyro_heading.heading_relative = 0.0f;
    
    printf("GyroOnlyHeading: reference set to %.1f deg\n", g_gyro_heading.reference_heading);
}

/**
  * @brief  清除参考零点
  * @retval None
  */
void GyroOnlyHeading_ClearReference(void)
{
    g_gyro_heading.reference_set = 0;
    g_gyro_heading.heading_relative = 0.0f;
    
    printf("GyroOnlyHeading: reference cleared\n");
}

/**
  * @brief  获取绝对航向
  * @retval 绝对航向 (0-360度)
  */
float GyroOnlyHeading_GetAbsoluteHeading(void)
{
    return g_gyro_heading.heading_absolute;
}

/**
  * @brief  获取相对航向
  * @retval 相对航向 (-180到+180度)
  */
float GyroOnlyHeading_GetRelativeHeading(void)
{
    return g_gyro_heading.heading_relative;
}

/**
  * @brief  设置陀螺仪比例因子
  * @param  scale: 比例因子 (默认1.0)
  * @retval None
  */
void GyroOnlyHeading_SetGyroScale(float scale)
{
    g_gyro_heading.config.gyro_scale = scale;
    printf("GyroOnlyHeading: gyro scale set to %.3f\n", scale);
}

/**
  * @brief  获取陀螺仪比例因子
  * @retval 比例因子
  */
float GyroOnlyHeading_GetGyroScale(void)
{
    return g_gyro_heading.config.gyro_scale;
}

/**
  * @brief  获取陀螺仪零偏
  * @retval 零偏值 (deg/s)
  */
float GyroOnlyHeading_GetGyroBias(void)
{
    return g_gyro_heading.gyro_bias;
}

/**
  * @brief  获取航向计算器状态
  * @retval 状态结构体指针
  */
GyroOnlyHeading_t* GyroOnlyHeading_GetState(void)
{
    return &g_gyro_heading;
}

/**
  * @brief  重置航向为指定值
  * @param  heading: 新的航向值 (度)
  * @retval None
  */
void GyroOnlyHeading_ResetHeading(float heading)
{
    g_gyro_heading.heading_absolute = NormalizeAngle360(heading);
    printf("GyroOnlyHeading: reset to %.1f deg\n", heading);
}

/* ==================== 私有函数 ==================== */

/**
  * @brief  角度归一化到0-360度
  * @param  angle: 输入角度
  * @retval 归一化角度
  */
static float NormalizeAngle360(float angle)
{
    while (angle < 0.0f) angle += 360.0f;
    while (angle >= 360.0f) angle -= 360.0f;
    return angle;
}

/**
  * @brief  角度归一化到-180到+180度
  * @param  angle: 输入角度
  * @retval 归一化角度
  */
static float NormalizeAngle180(float angle)
{
    angle = NormalizeAngle360(angle);
    if (angle > 180.0f) angle -= 360.0f;
    return angle;
}

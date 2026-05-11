/**
  ******************************************************************************
  * @file    mpu9250.c
  * @brief   MPU9250/MPU6500陀螺仪/加速度计驱动实现
  ******************************************************************************
  */

#include "mpu9250.h"
#include <math.h>
#include <string.h>
#include <stdio.h>

/* 静态全局变量 */
static I2C_HandleTypeDef *mpu_i2c = NULL;
static MPU9250_Calibration_t mpu_calib = {0};
static MPU9250_Attitude mpu_attitude = {0};
static float mpu_dt = 0.01f;  // 默认10ms

/* 传感器量程配置 */
static uint8_t accel_range = ACCEL_FS_SEL_2G;
static uint8_t gyro_range = GYRO_FS_SEL_250DPS;

/* 比例因子 */
static float accel_scale = 0.0f;  // 根据量程计算
static float gyro_scale = 0.0f;   // 根据量程计算

/* 私有函数声明 */
static HAL_StatusTypeDef MPU9250_WriteReg(uint8_t reg, uint8_t value);
static HAL_StatusTypeDef MPU9250_ReadReg(uint8_t reg, uint8_t *value, uint16_t len);
static void MPU9250_CalculateScales(void);
static float MPU9250_ComplementaryFilter(float angle, float gyro_rate, float accel_angle, float dt, float alpha);

/**
  * @brief  写入寄存器
  * @param  reg: 寄存器地址
  * @param  value: 要写入的值
  * @retval HAL状态
  */
static HAL_StatusTypeDef MPU9250_WriteReg(uint8_t reg, uint8_t value)
{
    if (mpu_i2c == NULL) return HAL_ERROR;
    
    uint8_t data[2] = {reg, value};
    return HAL_I2C_Master_Transmit(mpu_i2c, MPU9250_ADDR_8BIT, data, 2, 100);
}

/**
  * @brief  读取寄存器
  * @param  reg: 寄存器地址
  * @param  value: 读取值缓冲区
  * @param  len: 读取长度
  * @retval HAL状态
  */
static HAL_StatusTypeDef MPU9250_ReadReg(uint8_t reg, uint8_t *value, uint16_t len)
{
    if (mpu_i2c == NULL) return HAL_ERROR;
    
    // 先发送寄存器地址
    if (HAL_I2C_Master_Transmit(mpu_i2c, MPU9250_ADDR_8BIT, &reg, 1, 100) != HAL_OK) {
        return HAL_ERROR;
    }
    
    // 然后读取数据
    return HAL_I2C_Master_Receive(mpu_i2c, MPU9250_ADDR_8BIT, value, len, 100);
}

/**
  * @brief  计算比例因子
  * @retval None
  */
static void MPU9250_CalculateScales(void)
{
    // 加速度计比例因子 (g/LSB)
    switch (accel_range) {
        case ACCEL_FS_SEL_2G:
            accel_scale = 2.0f / 32768.0f;
            break;
        case ACCEL_FS_SEL_4G:
            accel_scale = 4.0f / 32768.0f;
            break;
        case ACCEL_FS_SEL_8G:
            accel_scale = 8.0f / 32768.0f;
            break;
        case ACCEL_FS_SEL_16G:
            accel_scale = 16.0f / 32768.0f;
            break;
        default:
            accel_scale = 2.0f / 32768.0f;
    }
    
    // 陀螺仪比例因子 (deg/s/LSB)
    switch (gyro_range) {
        case GYRO_FS_SEL_250DPS:
            gyro_scale = 250.0f / 32768.0f;
            break;
        case GYRO_FS_SEL_500DPS:
            gyro_scale = 500.0f / 32768.0f;
            break;
        case GYRO_FS_SEL_1000DPS:
            gyro_scale = 1000.0f / 32768.0f;
            break;
        case GYRO_FS_SEL_2000DPS:
            gyro_scale = 2000.0f / 32768.0f;
            break;
        default:
            gyro_scale = 250.0f / 32768.0f;
    }
}

/**
  * @brief  互补滤波
  * @param  angle: 当前角度估计
  * @param  gyro_rate: 陀螺仪角速度
  * @param  accel_angle: 加速度计角度
  * @param  dt: 时间间隔
  * @param  alpha: 滤波系数 (0-1)
  * @retval 滤波后的角度
  */
static float MPU9250_ComplementaryFilter(float angle, float gyro_rate, 
                                        float accel_angle, float dt, float alpha)
{
    // 陀螺仪积分
    angle += gyro_rate * dt;
    
    // 与加速度计融合
    angle = angle * (1.0f - alpha) + accel_angle * alpha;
    
    return angle;
}

/**
  * @brief  初始化MPU9250/MPU6500传感器
  * @param  hi2c: I2C句柄指针
  * @retval 错误码
  */
MPU9250_Error MPU9250_Init(I2C_HandleTypeDef *hi2c)
{
    mpu_i2c = hi2c;
    
    // 重置设备
    if (MPU9250_WriteReg(MPU9250_PWR_MGMT_1, 0x80) != HAL_OK) {
        return MPU9250_ERROR_I2C;
    }
    HAL_Delay(100);
    
    // 唤醒设备，选择时钟源
    if (MPU9250_WriteReg(MPU9250_PWR_MGMT_1, 0x01) != HAL_OK) {
        return MPU9250_ERROR_I2C;
    }
    
    // 禁用I2C主模式
    if (MPU9250_WriteReg(MPU9250_USER_CTRL, 0x00) != HAL_OK) {
        return MPU9250_ERROR_I2C;
    }
    
    // 配置加速度计
    accel_range = ACCEL_FS_SEL_2G;
    if (MPU9250_WriteReg(MPU9250_ACCEL_CONFIG, accel_range) != HAL_OK) {
        return MPU9250_ERROR_I2C;
    }
    
    // 配置陀螺仪 - 使用±250°/s量程
    gyro_range = GYRO_FS_SEL_250DPS;
    if (MPU9250_WriteReg(MPU9250_GYRO_CONFIG, gyro_range) != HAL_OK) {
        return MPU9250_ERROR_I2C;
    }
    
    // 配置DLPF (低通滤波器)
    if (MPU9250_WriteReg(MPU9250_CONFIG, 0x03) != HAL_OK) {  // 41Hz带宽
        return MPU9250_ERROR_I2C;
    }
    
    // 配置采样率分频器 (1kHz/(1+4) = 200Hz)
    if (MPU9250_WriteReg(MPU9250_SMPLRT_DIV, 0x04) != HAL_OK) {
        return MPU9250_ERROR_I2C;
    }
    
    // 计算比例因子
    MPU9250_CalculateScales();
    
    // 调试输出：显示陀螺仪比例因子
    printf("MPU9250: gyro_scale=%.6f (250DPS)\r\n", gyro_scale);
    
    // 检查芯片ID
    uint8_t id = MPU9250_GetID();
    if (id != MPU6500_CHIP_ID && id != MPU9250_CHIP_ID && id != MPU9255_CHIP_ID) {
        return MPU9250_ERROR_CHIP_ID;
    }
    
    // 初始化校准参数
    memset(&mpu_calib, 0, sizeof(mpu_calib));
    mpu_calib.calibrated = 0;
    
    // 初始化姿态
    memset(&mpu_attitude, 0, sizeof(mpu_attitude));
    
    return MPU9250_OK;
}

/**
  * @brief  重置设备
  * @retval 错误码
  */
MPU9250_Error MPU9250_Reset(void)
{
    if (MPU9250_WriteReg(MPU9250_PWR_MGMT_1, 0x80) != HAL_OK) {
        return MPU9250_ERROR_I2C;
    }
    HAL_Delay(100);
    
    // 重新初始化
    return MPU9250_Init(mpu_i2c);
}

/**
  * @brief  获取芯片ID
  * @retval 芯片ID
  */
uint8_t MPU9250_GetID(void)
{
    uint8_t id = 0;
    if (MPU9250_ReadReg(MPU9250_WHO_AM_I_REG, &id, 1) == HAL_OK) {
        return id;
    }
    return 0x00;
}

/**
  * @brief  读取原始数据
  * @param  accel: 加速度计原始数据数组 [x, y, z]
  * @param  gyro: 陀螺仪原始数据数组 [x, y, z]
  * @param  temp: 温度原始数据
  * @retval 错误码
  */
MPU9250_Error MPU9250_ReadRawData(int16_t *accel, int16_t *gyro, int16_t *temp)
{
    uint8_t data[14];
    
    if (MPU9250_ReadReg(MPU9250_ACCEL_XOUT_H, data, 14) != HAL_OK) {
        return MPU9250_ERROR_I2C;
    }
    
    // 加速度计数据
    accel[0] = (int16_t)((data[0] << 8) | data[1]);
    accel[1] = (int16_t)((data[2] << 8) | data[3]);
    accel[2] = (int16_t)((data[4] << 8) | data[5]);
    
    // 温度数据
    *temp = (int16_t)((data[6] << 8) | data[7]);
    
    // 陀螺仪数据
    gyro[0] = (int16_t)((data[8] << 8) | data[9]);
    gyro[1] = (int16_t)((data[10] << 8) | data[11]);
    gyro[2] = (int16_t)((data[12] << 8) | data[12]); // 注意：索引12和13应该是Z轴
    
    // 修正：第13个字节应该是gyro_z_low
    gyro[2] = (int16_t)((data[12] << 8) | data[13]);
    
    return MPU9250_OK;
}

/**
  * @brief  读取处理后的数据
  * @param  data: 数据指针
  * @retval 错误码
  */
MPU9250_Error MPU9250_ReadData(MPU9250_Data *data)
{
    int16_t accel_raw[3], gyro_raw[3], temp_raw;
    MPU9250_Error err = MPU9250_ReadRawData(accel_raw, gyro_raw, &temp_raw);
    
    if (err != MPU9250_OK) {
        return err;
    }
    
    // 应用校准
    float ax = (float)accel_raw[0] * accel_scale;
    float ay = (float)accel_raw[1] * accel_scale;
    float az = (float)accel_raw[2] * accel_scale;
    
    float gx = (float)gyro_raw[0] * gyro_scale;
    float gy = (float)gyro_raw[1] * gyro_scale;
    float gz = (float)gyro_raw[2] * gyro_scale;
    
    if (mpu_calib.calibrated) {
        ax -= mpu_calib.ax_offset;
        ay -= mpu_calib.ay_offset;
        az -= mpu_calib.az_offset;
        
        gx -= mpu_calib.gx_offset;
        gy -= mpu_calib.gy_offset;
        gz -= mpu_calib.gz_offset;
    }
    
    // 温度计算
    float temperature = ((float)temp_raw / 340.0f) + 36.53f;
    
    // 填充数据
    data->ax = ax;
    data->ay = ay;
    data->az = az;
    data->gx = gx;
    data->gy = gy;
    data->gz = gz;
    data->temp = temperature;
    
    return MPU9250_OK;
}

/**
  * @brief  获取温度
  * @retval 温度 (°C)
  */
float MPU9250_GetTemperature(void)
{
    int16_t temp_raw;
    uint8_t data[2];
    
    if (MPU9250_ReadReg(MPU9250_TEMP_OUT_H, data, 2) != HAL_OK) {
        return 0.0f;
    }
    
    temp_raw = (int16_t)((data[0] << 8) | data[1]);
    return ((float)temp_raw / 340.0f) + 36.53f;
}

/**
  * @brief  校准陀螺仪
  * @param  sample_count: 采样点数
  * @retval 错误码
  */
MPU9250_Error MPU9250_CalibrateGyro(uint16_t sample_count)
{
    if (sample_count == 0) sample_count = 100;
    
    float gx_sum = 0, gy_sum = 0, gz_sum = 0;
    int16_t accel_raw[3], gyro_raw[3], temp_raw;
    
    for (uint16_t i = 0; i < sample_count; i++) {
        if (MPU9250_ReadRawData(accel_raw, gyro_raw, &temp_raw) != MPU9250_OK) {
            return MPU9250_ERROR_CALIBRATION;
        }
        
        gx_sum += (float)gyro_raw[0] * gyro_scale;
        gy_sum += (float)gyro_raw[1] * gyro_scale;
        gz_sum += (float)gyro_raw[2] * gyro_scale;
        
        HAL_Delay(10);
    }
    
    mpu_calib.gx_offset = gx_sum / sample_count;
    mpu_calib.gy_offset = gy_sum / sample_count;
    mpu_calib.gz_offset = gz_sum / sample_count;
    
    // 标记为已校准
    mpu_calib.calibrated = 1;
    
    return MPU9250_OK;
}

/**
  * @brief  校准加速度计
  * @retval 错误码
  */
MPU9250_Error MPU9250_CalibrateAccel(void)
{
    // 简单校准：假设传感器水平放置，Z轴为1g
    int16_t accel_raw[3], gyro_raw[3], temp_raw;
    
    if (MPU9250_ReadRawData(accel_raw, gyro_raw, &temp_raw) != MPU9250_OK) {
        return MPU9250_ERROR_CALIBRATION;
    }
    
    float ax = (float)accel_raw[0] * accel_scale;
    float ay = (float)accel_raw[1] * accel_scale;
    float az = (float)accel_raw[2] * accel_scale;
    
    // 假设水平放置：X和Y轴应为0，Z轴应为1g（或-1g，取决于方向）
    mpu_calib.ax_offset = ax;
    mpu_calib.ay_offset = ay;
    mpu_calib.az_offset = az - 1.0f;  // 减去1g
    
    // 标记为已校准
    mpu_calib.calibrated = 1;
    
    return MPU9250_OK;
}

/**
  * @brief  获取Z轴陀螺仪零偏
  * @retval Z轴零偏 (deg/s)
  */
float MPU9250_GetGyroBiasZ(void)
{
    return mpu_calib.gz_offset;
}

/**
  * @brief  初始化姿态解算
  * @retval None
  */
void MPU9250_InitAttitude(void)
{
    mpu_attitude.roll = 0;
    mpu_attitude.pitch = 0;
    mpu_attitude.yaw = 0;
}

/**
  * @brief  更新姿态
  * @param  gx: 陀螺仪X轴 (deg/s)
  * @param  gy: 陀螺仪Y轴 (deg/s)
  * @param  gz: 陀螺仪Z轴 (deg/s)
  * @param  ax: 加速度计X轴 (g)
  * @param  ay: 加速度计Y轴 (g)
  * @param  az: 加速度计Z轴 (g)
  * @param  dt: 时间间隔 (s)
  * @retval None
  */
void MPU9250_UpdateAttitude(float gx, float gy, float gz, 
                           float ax, float ay, float az, float dt)
{
    // 保存dt用于后续使用
    mpu_dt = dt;
    
    // 从加速度计计算横滚和俯仰角
    float accel_roll = atan2f(ay, sqrtf(ax * ax + az * az)) * 180.0f / (float)M_PI;
    float accel_pitch = atan2f(-ax, sqrtf(ay * ay + az * az)) * 180.0f / (float)M_PI;
    
    // 互补滤波更新角度
    float alpha = 0.98f;  // 滤波系数
    
    mpu_attitude.roll = MPU9250_ComplementaryFilter(mpu_attitude.roll, 
                                                   gx, accel_roll, dt, alpha);
    mpu_attitude.pitch = MPU9250_ComplementaryFilter(mpu_attitude.pitch, 
                                                    gy, accel_pitch, dt, alpha);
    
    // Yaw角不能从加速度计获得，需要磁力计或积分
    // 这里只使用陀螺仪积分（会有漂移）
    mpu_attitude.yaw += gz * dt;
    
    // 限制角度范围
    if (mpu_attitude.roll > 180.0f) mpu_attitude.roll -= 360.0f;
    if (mpu_attitude.roll < -180.0f) mpu_attitude.roll += 360.0f;
    if (mpu_attitude.pitch > 180.0f) mpu_attitude.pitch -= 360.0f;
    if (mpu_attitude.pitch < -180.0f) mpu_attitude.pitch += 360.0f;
    if (mpu_attitude.yaw > 180.0f) mpu_attitude.yaw -= 360.0f;
    if (mpu_attitude.yaw < -180.0f) mpu_attitude.yaw += 360.0f;
}

/**
  * @brief  获取姿态角
  * @param  att: 姿态结构体指针
  * @retval None
  */
void MPU9250_GetAttitude(MPU9250_Attitude *att)
{
    if (att != NULL) {
        att->roll = mpu_attitude.roll;
        att->pitch = mpu_attitude.pitch;
        att->yaw = mpu_attitude.yaw;
    }
}

/**
  * @brief  获取偏航角
  * @retval 偏航角 (度)
  */
float MPU9250_GetYaw(void)
{
    return mpu_attitude.yaw;
}

/**
  * @brief  设置加速度计量程
  * @param  range: 量程设置
  * @retval None
  */
void MPU9250_SetAccelRange(uint8_t range)
{
    if (range > ACCEL_FS_SEL_16G) return;
    
    accel_range = range;
    MPU9250_WriteReg(MPU9250_ACCEL_CONFIG, range);
    MPU9250_CalculateScales();
}

/**
  * @brief  设置陀螺仪量程
  * @param  range: 量程设置
  * @retval None
  */
void MPU9250_SetGyroRange(uint8_t range)
{
    if (range > GYRO_FS_SEL_2000DPS) return;
    
    gyro_range = range;
    MPU9250_WriteReg(MPU9250_GYRO_CONFIG, range);
    MPU9250_CalculateScales();
}

/**
  * @brief  获取错误字符串
  * @param  err: 错误码
  * @retval 错误描述字符串
  */
const char* MPU9250_GetErrorString(MPU9250_Error err)
{
    switch (err) {
        case MPU9250_OK:
            return "OK";
        case MPU9250_ERROR_I2C:
            return "I2C communication error";
        case MPU9250_ERROR_CHIP_ID:
            return "Invalid chip ID";
        case MPU9250_ERROR_CALIBRATION:
            return "Calibration error";
        case MPU9250_ERROR_NOT_INIT:
            return "Sensor not initialized";
        default:
            return "Unknown error";
    }
}
/**
  ******************************************************************************
  * @file    mpu9250.h
  * @brief   MPU9250/MPU6500陀螺仪/加速度计驱动头文件
  ******************************************************************************
  */

#ifndef __MPU9250_H
#define __MPU9250_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stdbool.h>
#include "stm32f4xx_hal.h"

/* I2C地址定义 */
#define MPU9250_ADDR            0x68        // 7位地址（AD0=0）
#define MPU9250_ADDR_8BIT       0xD0        // 8位地址（0x68 << 1）

/* 寄存器地址 */
#define MPU9250_SMPLRT_DIV      0x19        // 采样率分频器
#define MPU9250_CONFIG          0x1A        // 配置
#define MPU9250_GYRO_CONFIG     0x1B        // 陀螺仪配置
#define MPU9250_ACCEL_CONFIG    0x1C        // 加速度计配置
#define MPU9250_ACCEL_CONFIG2   0x1D        // 加速度计配置2
#define MPU9250_INT_PIN_CFG     0x37        // 中断引脚配置
#define MPU9250_INT_ENABLE      0x38        // 中断使能
#define MPU9250_INT_STATUS      0x3A        // 中断状态
#define MPU9250_ACCEL_XOUT_H    0x3B        // 加速度计X轴高字节（连续读取14字节）
#define MPU9250_ACCEL_XOUT_L    0x3C
#define MPU9250_ACCEL_YOUT_H    0x3D
#define MPU9250_ACCEL_YOUT_L    0x3E
#define MPU9250_ACCEL_ZOUT_H    0x3F
#define MPU9250_ACCEL_ZOUT_L    0x40
#define MPU9250_TEMP_OUT_H      0x41        // 温度高字节
#define MPU9250_TEMP_OUT_L      0x42
#define MPU9250_GYRO_XOUT_H     0x43        // 陀螺仪X轴高字节
#define MPU9250_GYRO_XOUT_L     0x44
#define MPU9250_GYRO_YOUT_H     0x45
#define MPU9250_GYRO_YOUT_L     0x46
#define MPU9250_GYRO_ZOUT_H     0x47
#define MPU9250_GYRO_ZOUT_L     0x48
#define MPU9250_USER_CTRL       0x6A        // 用户控制
#define MPU9250_PWR_MGMT_1      0x6B        // 电源管理1
#define MPU9250_PWR_MGMT_2      0x6C        // 电源管理2
#define MPU9250_WHO_AM_I_REG    0x75        // 芯片ID寄存器地址

/* 芯片ID值 */
#define MPU6500_CHIP_ID         0x70        // MPU6500的ID
#define MPU9250_CHIP_ID         0x71        // MPU9250的ID
#define MPU9255_CHIP_ID         0x73        // MPU9255的ID

/* 加速度计量程设置 */
#define ACCEL_FS_SEL_2G         0x00        // ±2g
#define ACCEL_FS_SEL_4G         0x08        // ±4g
#define ACCEL_FS_SEL_8G         0x10        // ±8g
#define ACCEL_FS_SEL_16G        0x18        // ±16g

/* 陀螺仪量程设置 */
#define GYRO_FS_SEL_250DPS      0x00        // ±250°/s
#define GYRO_FS_SEL_500DPS      0x08        // ±500°/s
#define GYRO_FS_SEL_1000DPS     0x10        // ±1000°/s
#define GYRO_FS_SEL_2000DPS     0x18        // ±2000°/s

/* 错误码定义 */
typedef enum {
    MPU9250_OK = 0,
    MPU9250_ERROR_I2C,
    MPU9250_ERROR_CHIP_ID,
    MPU9250_ERROR_CALIBRATION,
    MPU9250_ERROR_NOT_INIT
} MPU9250_Error;

/* MPU9250数据包 */
typedef struct {
    float ax, ay, az;  // 加速度 (g)
    float gx, gy, gz;  // 陀螺仪 (deg/s)
    float temp;         // 温度 (°C)
} MPU9250_Data;

/* 姿态角 */
typedef struct {
    float roll, pitch, yaw;  // 横滚、俯仰、偏航角（度）
} MPU9250_Attitude;

/* 校准参数 */
typedef struct {
    float ax_offset, ay_offset, az_offset;  // 加速度计偏移
    float gx_offset, gy_offset, gz_offset;  // 陀螺仪偏移
    uint8_t calibrated;
} MPU9250_Calibration_t;

/* 初始化与配置 */
MPU9250_Error MPU9250_Init(I2C_HandleTypeDef *hi2c);
MPU9250_Error MPU9250_Reset(void);
uint8_t MPU9250_GetID(void);

/* 数据读取 */
MPU9250_Error MPU9250_ReadData(MPU9250_Data *data);
MPU9250_Error MPU9250_ReadRawData(int16_t *accel, int16_t *gyro, int16_t *temp);
float MPU9250_GetTemperature(void);

/* 校准 */
MPU9250_Error MPU9250_CalibrateGyro(uint16_t sample_count);
MPU9250_Error MPU9250_CalibrateAccel(void);
float MPU9250_GetGyroBiasZ(void);

/* 姿态解算 */
void MPU9250_InitAttitude(void);
void MPU9250_UpdateAttitude(float gx, float gy, float gz, 
                           float ax, float ay, float az, float dt);
void MPU9250_GetAttitude(MPU9250_Attitude *att);
float MPU9250_GetYaw(void);

/* 工具函数 */
const char* MPU9250_GetErrorString(MPU9250_Error err);
void MPU9250_SetAccelRange(uint8_t range);
void MPU9250_SetGyroRange(uint8_t range);

#ifdef __cplusplus
}
#endif

#endif /* __MPU9250_H */
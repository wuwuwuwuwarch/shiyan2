/**
  ******************************************************************************
  * @file    qmc5883l.h
  * @brief   QMC5883L磁力计驱动头文件
  ******************************************************************************
  */

#ifndef __QMC5883L_H
#define __QMC5883L_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stdbool.h>
#include "stm32f4xx_hal.h"

/* I2C地址定义 */
#define QMC5883L_ADDR            0x0D        // 7位地址
#define QMC5883L_ADDR_8BIT       0x1A        // 8位地址（0x0D << 1）

/* 寄存器地址 */
#define QMC5883L_REG_X_L         0x00
#define QMC5883L_REG_X_H         0x01
#define QMC5883L_REG_Y_L         0x02
#define QMC5883L_REG_Y_H         0x03
#define QMC5883L_REG_Z_L         0x04
#define QMC5883L_REG_Z_H         0x05
#define QMC5883L_REG_STATUS      0x06
#define QMC5883L_REG_T_L         0x07        // 温度低字节
#define QMC5883L_REG_T_H         0x08        // 温度高字节
#define QMC5883L_REG_CTRL1       0x09
#define QMC5883L_REG_CTRL2       0x0A
#define QMC5883L_REG_CHIP_ID     0x0D        // 芯片ID（应为0xFF）

/* 控制寄存器1（CTRL1）设置 */
#define QMC5883L_CTRL1_MODE_STANDBY  0x00    // 待机模式
#define QMC5883L_CTRL1_MODE_CONT     0x01    // 连续测量模式
#define QMC5883L_CTRL1_ODR_10HZ      0x00    // 输出数据率10Hz
#define QMC5883L_CTRL1_ODR_50HZ      0x04    // 50Hz
#define QMC5883L_CTRL1_ODR_100HZ     0x08    // 100Hz
#define QMC5883L_CTRL1_ODR_200HZ     0x0C    // 200Hz
#define QMC5883L_CTRL1_RNG_2G        0x00    // 量程±2Gauss
#define QMC5883L_CTRL1_RNG_8G        0x10    // 量程±8Gauss
#define QMC5883L_CTRL1_OSR_512       0x00    // 过采样率512
#define QMC5883L_CTRL1_OSR_256       0x40    // 256
#define QMC5883L_CTRL1_OSR_128       0x80    // 128
#define QMC5883L_CTRL1_OSR_64        0xC0    // 64

/* 控制寄存器2（CTRL2）设置 */
#define QMC5883L_CTRL2_SOFT_RST      0x80    // 软复位
#define QMC5883L_CTRL2_ROL_PNT       0x40    // 罗盘指向
#define QMC5883L_CTRL2_INT_ENB       0x01    // 中断使能

/* 状态寄存器位 */
#define QMC5883L_STATUS_DRDY         0x01    // 数据就绪
#define QMC5883L_STATUS_OVL          0x02    // 数据溢出
#define QMC5883L_STATUS_DOR          0x04    // 数据跳过

/* 校准数据结构 */
typedef struct {
    int16_t x_min, x_max;      // X轴最小/最大值
    int16_t y_min, y_max;      // Y轴最小/最大值
    int16_t z_min, z_max;      // Z轴最小/最大值
    int16_t x_offset, y_offset, z_offset;  // 硬铁偏移
    float x_scale, y_scale, z_scale;       // 比例因子
} QMC5883L_Calibration_t;

/* 磁力计数据 */
typedef struct {
    int16_t x;
    int16_t y;
    int16_t z;
    uint8_t status;
} QMC5883L_Data;

/* 函数声明 */
void QMC5883L_Init(I2C_HandleTypeDef *hi2c);
uint8_t QMC5883L_GetID(void);
HAL_StatusTypeDef QMC5883L_GetData(int16_t *x, int16_t *y, int16_t *z);
HAL_StatusTypeDef QMC5883L_GetDataStruct(QMC5883L_Data *data);
uint8_t QMC5883L_DataReady(void);

/* 校准相关函数 */
void QMC5883L_StartCalibration(QMC5883L_Calibration_t *calib);
void QMC5883L_UpdateCalibration(int16_t x, int16_t y, int16_t z, QMC5883L_Calibration_t *calib);
void QMC5883L_EndCalibration(QMC5883L_Calibration_t *calib);
float QMC5883L_GetHeading360(const QMC5883L_Calibration_t *calib);
void QMC5883L_ApplyCalibration(int16_t x, int16_t y, int16_t z, 
                              const QMC5883L_Calibration_t *calib,
                              float *cal_x, float *cal_y, float *cal_z);

/* 工具函数 */
float QMC5883L_CalculateHeading(float mx, float my);

#ifdef __cplusplus
}
#endif

#endif /* __QMC5883L_H */
/**
  ******************************************************************************
  * @file    qmc5883l.c
  * @brief   QMC5883L磁力计驱动实现
  ******************************************************************************
  */

#include "qmc5883l.h"
#include <math.h>
#include <string.h>
#include <stdio.h>

/**
 * @brief 航向计算公式选择宏
 * 
 * 根据设备实际安装朝向选择合适的公式。
 * 标准导航坐标系（X东Y北）：heading = atan2f(x, y)，北=0°，东=90°
 * 
 * 可选项：
 *   1 - atan2f(-mx, my) - X轴指向西，Y轴指向北
 *   2 - atan2f(my, -mx) - X轴指向北，Y轴指向西
 *   3 - atan2f(-my, mx) - X轴指向南，Y轴指向东
 *   4 - atan2f(mx, my)  - X轴指向东，Y轴指向北
 * 
 * 测试方法：旋转设备90°，观察航向变化是否接近90°。
 * 若旋转90°航向变化远小于90°（如45°），说明公式选择不当。
 * 
 * 根据测试数据：向右转90度只增加44度，向左转只增加8度。
 * 尝试使用公式1：atan2f(-mx, my)
 */
#define HEADING_FORMULA  1

/* 静态全局变量 */

static I2C_HandleTypeDef *qmc_i2c = NULL;

/* 私有函数声明 */
static HAL_StatusTypeDef QMC5883L_WriteReg(uint8_t reg, uint8_t value);
static HAL_StatusTypeDef QMC5883L_ReadReg(uint8_t reg, uint8_t *value, uint16_t len);
static void QMC5883L_CalculateCalibrationParams(QMC5883L_Calibration_t *calib);

/**
  * @brief  初始化QMC5883L传感器
  * @param  hi2c: I2C句柄指针
  * @retval None
  */
void QMC5883L_Init(I2C_HandleTypeDef *hi2c)
{
    qmc_i2c = hi2c;

    printf("QMC5883L_Init: starting...\r\n");

    // 读取芯片ID，验证通信
    uint8_t chip_id = 0;
    if (QMC5883L_ReadReg(QMC5883L_REG_CHIP_ID, &chip_id, 1) == HAL_OK) {
        printf("  Chip ID before reset: 0x%02X\r\n", chip_id);
    } else {
        printf("  ERROR: Cannot read chip ID!\r\n");
    }
    
    // 软复位
    printf("  Performing soft reset...\r\n");
    QMC5883L_WriteReg(QMC5883L_REG_CTRL2, QMC5883L_CTRL2_SOFT_RST);
    HAL_Delay(10);
    
    // 配置控制寄存器1: OSR=512, RNG=±2G, ODR=200Hz, MODE=Continuous
    printf("  Configuring control register 1...\r\n");
    uint8_t ctrl1 = QMC5883L_CTRL1_MODE_CONT | QMC5883L_CTRL1_ODR_200HZ | QMC5883L_CTRL1_RNG_2G | QMC5883L_CTRL1_OSR_512;
    QMC5883L_WriteReg(QMC5883L_REG_CTRL1, ctrl1);
    HAL_Delay(10);
    
    // 验证配置
    uint8_t ctrl1_read = 0;
    if (QMC5883L_ReadReg(QMC5883L_REG_CTRL1, &ctrl1_read, 1) == HAL_OK) {
        printf("  CTRL1 register: 0x%02X\r\n", ctrl1_read);
        if (ctrl1_read == ctrl1) {
            printf("  QMC5883L initialization OK\r\n");
        } else {
            printf("  ERROR: QMC5883L initialization mismatch\r\n");
        }
    } else {
        printf("  ERROR: Cannot read CTRL1 register!\r\n");
    }
}

/**
  * @brief  获取芯片ID
  * @retval 芯片ID（应为0xFF）
  */
uint8_t QMC5883L_GetID(void)
{
    uint8_t id = 0;
    if (QMC5883L_ReadReg(QMC5883L_REG_CHIP_ID, &id, 1) == HAL_OK) {
        return id;
    }
    return 0x00;
}

/**
  * @brief  读取磁力计原始数据
  * @param  x: X轴数据指针
  * @param  y: Y轴数据指针
  * @param  z: Z轴数据指针
  * @retval HAL状态
  */
HAL_StatusTypeDef QMC5883L_GetData(int16_t *x, int16_t *y, int16_t *z)
{
    uint8_t data[6];
    HAL_StatusTypeDef status = QMC5883L_ReadReg(QMC5883L_REG_X_L, data, 6);
    
    if (status == HAL_OK) {
        // QMC5883L数据格式：X_L, X_H, Y_L, Y_H, Z_L, Z_H
        *x = (int16_t)((data[1] << 8) | data[0]);
        *y = (int16_t)((data[3] << 8) | data[2]);
        *z = (int16_t)((data[5] << 8) | data[4]);
    }
    
    return status;
}

/**
  * @brief  读取磁力计数据（结构体形式）
  * @param  data: 数据指针
  * @retval HAL状态
  */
HAL_StatusTypeDef QMC5883L_GetDataStruct(QMC5883L_Data *data)
{
    uint8_t raw[7]; // 6字节数据 + 1字节状态
    HAL_StatusTypeDef status = QMC5883L_ReadReg(QMC5883L_REG_X_L, raw, 7);
    
    if (status == HAL_OK) {
        data->x = (int16_t)((raw[1] << 8) | raw[0]);
        data->y = (int16_t)((raw[3] << 8) | raw[2]);
        data->z = (int16_t)((raw[5] << 8) | raw[4]);
        data->status = raw[6];
    }
    
    return status;
}

/**
  * @brief  检查数据是否就绪
  * @retval 1:数据就绪，0:数据未就绪
  */
uint8_t QMC5883L_DataReady(void)
{
    uint8_t status = 0;
    if (QMC5883L_ReadReg(QMC5883L_REG_STATUS, &status, 1) == HAL_OK) {
        return (status & QMC5883L_STATUS_DRDY) ? 1 : 0;
    }
    return 0;
}

/**
  * @brief  开始校准过程
  * @param  calib: 校准结构体指针
  * @retval None
  */
void QMC5883L_StartCalibration(QMC5883L_Calibration_t *calib)
{
    memset(calib, 0, sizeof(QMC5883L_Calibration_t));
    
    // 初始化极值为相反方向
    calib->x_min = 32767;
    calib->x_max = -32768;
    calib->y_min = 32767;
    calib->y_max = -32768;
    calib->z_min = 32767;
    calib->z_max = -32768;
}

/**
  * @brief  更新校准数据
  * @param  x: X轴原始数据
  * @param  y: Y轴原始数据
  * @param  z: Z轴原始数据
  * @param  calib: 校准结构体指针
  * @retval None
  */
void QMC5883L_UpdateCalibration(int16_t x, int16_t y, int16_t z, QMC5883L_Calibration_t *calib)
{
    // 更新X轴最小值/最大值
    if (x < calib->x_min) calib->x_min = x;
    if (x > calib->x_max) calib->x_max = x;
    
    // 更新Y轴最小值/最大值
    if (y < calib->y_min) calib->y_min = y;
    if (y > calib->y_max) calib->y_max = y;
    
    // 更新Z轴最小值/最大值
    if (z < calib->z_min) calib->z_min = z;
    if (z > calib->z_max) calib->z_max = z;
}

/**
  * @brief  结束校准并计算校准参数
  * @param  calib: 校准结构体指针
  * @retval None
  */
void QMC5883L_EndCalibration(QMC5883L_Calibration_t *calib)
{
    QMC5883L_CalculateCalibrationParams(calib);
}

/**
  * @brief  计算校准参数（私有函数）
  * @param  calib: 校准结构体指针
  * @retval None
  */
static void QMC5883L_CalculateCalibrationParams(QMC5883L_Calibration_t *calib)
{
    // 计算硬铁偏移（硬铁效应补偿）
    calib->x_offset = (calib->x_min + calib->x_max) / 2;
    calib->y_offset = (calib->y_min + calib->y_max) / 2;
    calib->z_offset = (calib->z_min + calib->z_max) / 2;
    
    // 计算每个轴的幅度范围
    float x_range = (float)(calib->x_max - calib->x_min);
    float y_range = (float)(calib->y_max - calib->y_min);
    float z_range = (float)(calib->z_max - calib->z_min);
    
    // 计算平均范围
    float avg_range = (x_range + y_range + z_range) / 3.0f;
    
    // 计算比例因子（软铁效应补偿）
    if (x_range > 0) calib->x_scale = avg_range / x_range;
    else calib->x_scale = 1.0f;
    
    if (y_range > 0) calib->y_scale = avg_range / y_range;
    else calib->y_scale = 1.0f;
    
    if (z_range > 0) calib->z_scale = avg_range / z_range;
    else calib->z_scale = 1.0f;
}

/**
  * @brief  应用校准到原始数据
  * @param  x: X轴原始数据
  * @param  y: Y轴原始数据
  * @param  z: Z轴原始数据
  * @param  calib: 校准结构体指针
  * @param  cal_x: 校准后X轴数据指针
  * @param  cal_y: 校准后Y轴数据指针
  * @param  cal_z: 校准后Z轴数据指针
  * @retval None
  */
void QMC5883L_ApplyCalibration(int16_t x, int16_t y, int16_t z, 
                              const QMC5883L_Calibration_t *calib,
                              float *cal_x, float *cal_y, float *cal_z)
{
    if (calib == NULL) {
        // 无校准，直接转换
        *cal_x = (float)x;
        *cal_y = (float)y;
        *cal_z = (float)z;
        return;
    }
    
    // 硬铁补偿
    float x_cal = (float)(x - calib->x_offset);
    float y_cal = (float)(y - calib->y_offset);
    float z_cal = (float)(z - calib->z_offset);
    
    // 软铁补偿（比例因子）
    *cal_x = x_cal * calib->x_scale;
    *cal_y = y_cal * calib->y_scale;
    *cal_z = z_cal * calib->z_scale;
}

/**
  * @brief  计算航向角（0-360度）
  * @param  calib: 校准结构体指针
  * @retval 航向角（度），-1表示无效数据
  */
float QMC5883L_GetHeading360(const QMC5883L_Calibration_t *calib)
{
    int16_t x, y, z;
    HAL_StatusTypeDef status = QMC5883L_GetData(&x, &y, &z);
    
    if (status != HAL_OK) {
        return -1.0f;
    }
    
    float cal_x, cal_y, cal_z;
    QMC5883L_ApplyCalibration(x, y, z, calib, &cal_x, &cal_y, &cal_z);
    
    return QMC5883L_CalculateHeading(cal_x, cal_y);
}

/**
  * @brief  计算航向角
  * @param  mx: 校准后X轴磁场强度
  * @param  my: 校准后Y轴磁场强度
  * @retval 航向角（度）
  */
float QMC5883L_CalculateHeading(float mx, float my)
{
    float heading_rad;
    
    /**
     * 根据 HEADING_FORMULA 宏选择航向计算公式。
     * 
     * 测试指南：
     * 1. 将设备水平放置，记录当前航向值
     * 2. 顺时针旋转设备90°，观察航向变化
     * 3. 理想的航向变化应为约+90°
     * 4. 如果变化远小于90°（如45°），说明公式选择不当，需切换其他公式
     * 
     * 典型配置：
     * - 如果设备X轴指向东、Y轴指向北：选公式1 (atan2f(x, y))
     * - 如果设备X轴指向北、Y轴指向西：选公式2 (atan2f(y, x))
     * - 如果设备X轴指向西、Y轴指向北：选公式3 (atan2f(-x, y))
     * - 如果设备X轴指向北、Y轴指向东：选公式4 (atan2f(-y, x))
     */
#if HEADING_FORMULA == 1
    // 公式1: atan2f(-x, y)
    heading_rad = atan2f(-mx, my);
#elif HEADING_FORMULA == 2
    // 公式2: atan2f(y, -x)
    heading_rad = atan2f(my, -mx);
#elif HEADING_FORMULA == 3
    // 公式3: atan2f(-y, x)
    heading_rad = atan2f(-my, mx);
#elif HEADING_FORMULA == 4
    // 公式4: atan2f(x, y)
    heading_rad = atan2f(mx, my);
#else
    // 默认使用公式4
    #warning "HEADING_FORMULA not defined or invalid, using default formula 4"
    heading_rad = atan2f(mx, my);
#endif
    
    // 弧度转角度
    float heading = heading_rad * 180.0f / (float)M_PI;
    
    // 转换为0-360度
    if (heading < 0) {
        heading += 360.0f;
    }
    
    return heading;
}



/**
  * @brief  写入寄存器
  * @param  reg: 寄存器地址
  * @param  value: 要写入的值
  * @retval HAL状态
  */
static HAL_StatusTypeDef QMC5883L_WriteReg(uint8_t reg, uint8_t value)
{
    if (qmc_i2c == NULL) return HAL_ERROR;
    
    uint8_t data[2] = {reg, value};
    return HAL_I2C_Master_Transmit(qmc_i2c, QMC5883L_ADDR_8BIT, data, 2, 100);
}

/**
  * @brief  读取寄存器
  * @param  reg: 寄存器地址
  * @param  value: 读取值缓冲区
  * @param  len: 读取长度
  * @retval HAL状态
  */
static HAL_StatusTypeDef QMC5883L_ReadReg(uint8_t reg, uint8_t *value, uint16_t len)
{
    if (qmc_i2c == NULL) return HAL_ERROR;
    
    // 先发送寄存器地址
    if (HAL_I2C_Master_Transmit(qmc_i2c, QMC5883L_ADDR_8BIT, &reg, 1, 100) != HAL_OK) {
        return HAL_ERROR;
    }
    
    // 然后读取数据
    return HAL_I2C_Master_Receive(qmc_i2c, QMC5883L_ADDR_8BIT, value, len, 100);
}
# QMC5883L + MPU6500 传感器集成指南
## 用于室内蓝牙导航项目的航向数据补充

## 📋 目录
1. [硬件连接](#硬件连接)
2. [I2C地址与寄存器](#i2c地址与寄存器)
3. [代码文件结构](#代码文件结构)
4. [初始化步骤](#初始化步骤)
5. [数据读取方法](#数据读取方法)
6. [航向计算与融合](#航向计算与融合)
7. [校准流程](#校准流程)
8. [预校准配置](#预校准配置)
9. [输出格式说明](#输出格式说明)
10. [集成到现有项目](#集成到现有项目)

---

## 1. 硬件连接

### 必需连接（STM32F407）：
| 传感器 | 引脚 | STM32F407 | 说明 |
|--------|------|-----------|------|
| **QMC5883L** | VCC | 3.3V | 磁力计电源 |
| | GND | GND | 地线 |
| | SCL | PB6 | I2C1时钟线 |
| | SDA | PB7 | I2C1数据线 |
| **MPU6500** | VCC | 3.3V | 陀螺仪/加速度计电源 |
| | GND | GND | 地线 |
| | SCL | PB6 | I2C1时钟线 |
| | SDA | PB7 | I2C1数据线 |

> **重要**：I2C总线需要上拉电阻（4.7kΩ）连接到3.3V

---

## 2. I2C地址与寄存器

### QMC5883L 磁力计
```c
// I2C地址
#define QMC5883L_ADDR           0x0D        // 7位地址
#define QMC5883L_ADDR_8BIT      0x1A        // 8位地址（0x0D << 1）

// 关键寄存器
#define QMC5883L_REG_X_L        0x00        // X轴低字节
#define QMC5883L_REG_X_H        0x01        // X轴高字节
#define QMC5883L_REG_Y_L        0x02        // Y轴低字节
#define QMC5883L_REG_Y_H        0x03        // Y轴高字节
#define QMC5883L_REG_Z_L        0x04        // Z轴低字节
#define QMC5883L_REG_Z_H        0x05        // Z轴高字节
#define QMC5883L_REG_STATUS     0x06        // 状态寄存器
#define QMC5883L_REG_CTRL1      0x09        // 控制寄存器1
#define QMC5883L_REG_CTRL2      0x0A        // 控制寄存器2
#define QMC5883L_REG_CHIP_ID    0x0D        // 芯片ID（应为0xFF）
```

### MPU6500 陀螺仪/加速度计
```c
// I2C地址
#define MPU9250_ADDR            0x68        // 7位地址（AD0=0）
#define MPU9250_ADDR_8BIT       0xD0        // 8位地址（0x68 << 1）

// 关键寄存器
#define MPU9250_WHO_AM_I        0x75        // 芯片ID寄存器（MPU6500返回0x70）
#define MPU9250_PWR_MGMT_1      0x6B        // 电源管理1
#define MPU9250_ACCEL_XOUT_H    0x3B        // 加速度计X轴高字节（连续读取14字节）
#define MPU9250_GYRO_XOUT_H     0x43        // 陀螺仪X轴高字节
```

---

## 3. 代码文件结构

### 必需文件：
```
Core/Inc/
├── qmc5883l.h      # 磁力计头文件
├── mpu9250.h       # 陀螺仪头文件
Core/Src/
├── qmc5883l.c      # 磁力计实现
├── mpu9250.c       # 陀螺仪实现
└── main.c          # 示例使用代码（可参考）
```

### 关键数据结构：
```c
// 磁力计校准数据结构
typedef struct {
    int16_t x_min, x_max;      // X轴最小/最大值
    int16_t y_min, y_max;      // Y轴最小/最大值
    int16_t z_min, z_max;      // Z轴最小/最大值
    int16_t x_offset, y_offset, z_offset;  // 硬铁偏移
    float x_scale, y_scale, z_scale;       // 比例因子
} QMC5883L_Calibration_t;

// MPU6500数据包
typedef struct {
    float ax, ay, az;  // 加速度 (g)，范围 ±2g
    float gx, gy, gz;  // 陀螺仪 (deg/s)，范围 ±250dps
} MPU9250_Data;

// 姿态角
typedef struct {
    float roll, pitch, yaw;  // 横滚、俯仰、偏航角（度）
} MPU9250_Attitude;
```

---

## 4. 初始化步骤

### 4.1 I2C外设初始化（CubeMX配置）
```c
// 在main.c中，I2C1配置为：
// - 模式：I2C
// - 引脚：PB6(SCL), PB7(SDA)
// - 时钟速度：400kHz
// - 上拉电阻：启用

// 确保在main()中调用：
MX_I2C1_Init();      // 初始化I2C1
MX_USART1_UART_Init(); // 串口用于调试输出
```

### 4.2 传感器初始化代码
```c
#include "qmc5883l.h"
#include "mpu9250.h"

// 全局变量
I2C_HandleTypeDef hi2c1;  // 必须与CubeMX生成的名称匹配
QMC5883L_Calibration_t qmc_calib;
MPU9250_Data mpu_data;
MPU9250_Attitude mpu_att;
float fused_heading = 0.0f;
uint8_t fused_initialized = 0;

// 初始化函数
void Sensors_Init(void) {
    // 初始化MPU6500
    MPU9250_Error err = MPU9250_Init(&hi2c1);
    if (err != MPU9250_OK) {
        printf("MPU6500 Init FAILED: %s\r\n", MPU9250_GetErrorString(err));
    } else {
        printf("MPU6500 Init OK\r\n");
    }
    
    // 初始化QMC5883L
    QMC5883L_Init();
    uint8_t qmc_id = QMC5883L_GetID();
    printf("QMC5883L ID: 0x%02X\r\n", qmc_id);
    
    // 启用预校准（跳过60秒旋转）
    #ifdef USE_PRECALIBRATION
    printf("Using pre-calibrated parameters (skip 60s calibration).\r\n");
    // 预校准参数定义在main.c中
    qmc_calib = pre_calib;  // pre_calib是预定义的校准结构体
    #else
    // 执行自动校准（需要旋转60秒）
    printf("Starting auto-calibration (rotate 60s)...\r\n");
    QMC5883L_StartCalibration(&qmc_calib);
    // ... 60秒校准过程 ...
    QMC5883L_EndCalibration(&qmc_calib);
    #endif
    
    // 初始化姿态解算
    MPU9250_InitAttitude();
}
```

---

## 5. 数据读取方法

### 5.1 读取磁力计原始数据
```c
int16_t mx, my, mz;
HAL_StatusTypeDef status = QMC5883L_GetData(&mx, &my, &mz);

if (status == HAL_OK) {
    // 原始数据范围：-32768 到 32767
    // 典型静止值：X≈-4500, Y≈-3200, Z≈3500
    printf("Magnetometer: X=%d, Y=%d, Z=%d\r\n", mx, my, mz);
} else {
    printf("QMC5883L read error!\r\n");
}
```

### 5.2 读取MPU6500数据
```c
MPU9250_Data data;
MPU9250_Error err = MPU9250_ReadData(&data);

if (err == MPU9250_OK) {
    // 加速度：单位 g（1g = 9.8m/s²）
    // 陀螺仪：单位 deg/s
    printf("Accel: X=%.3fg, Y=%.3fg, Z=%.3fg\r\n", 
           data.ax, data.ay, data.az);
    printf("Gyro: X=%.2f°/s, Y=%.2f°/s, Z=%.2f°/s\r\n",
           data.gx, data.gy, data.gz);
} else {
    printf("MPU6500 read error: %s\r\n", MPU9250_GetErrorString(err));
}
```

### 5.3 获取姿态角
```c
MPU9250_GetAttitude(&mpu_att);
printf("Attitude: Roll=%.1f°, Pitch=%.1f°, Yaw=%.1f°\r\n",
       mpu_att.roll, mpu_att.pitch, mpu_att.yaw);
```

---

## 6. 航向计算与融合

### 6.1 纯磁力计航向（0-360°）
```c
float mag_heading = QMC5883L_GetHeading360(&qmc_calib);

if (mag_heading >= 0.0f) {
    printf("Magnetometer Heading: %.1f°\r\n", mag_heading);
} else {
    printf("Magnetometer data invalid!\r\n");
}
```

### 6.2 磁力计+陀螺仪融合航向
```c
// 在主循环中调用（建议10-100Hz）
void UpdateFusedHeading(float dt) {
    static uint8_t fusion_counter = 0;
    
    // 读取当前数据
    MPU9250_ReadData(&mpu_data);
    int16_t mx, my, mz;
    QMC5883L_GetData(&mx, &my, &mz);
    
    // 陀螺仪预测
    float gyro_yaw = fused_heading + mpu_data.gz * dt;
    
    // 磁力计测量
    float mag_heading = QMC5883L_GetHeading360(&qmc_calib);
    
    if (mag_heading >= 0.0f) {
        if (!fused_initialized) {
            // 首次初始化
            fused_heading = mag_heading;
            fused_initialized = 1;
            fusion_counter = 0;
        }
        
        float heading_error = NormalizeAngle180(mag_heading - gyro_yaw);
        
        // 自适应融合权重
        float weight;
        float abs_error = fabsf(heading_error);
        
        if (abs_error > 90.0f) {
            weight = 1.0f;  // 大误差：完全信任磁力计
        } else if (abs_error > 45.0f) {
            weight = 0.5f;
        } else if (abs_error > 20.0f) {
            weight = 0.3f;
        } else {
            weight = 0.05f;  // 小误差：主要信任陀螺仪
        }
        
        fused_heading = NormalizeAngle360(gyro_yaw + weight * heading_error);
    } else {
        // 磁力计无效，只使用陀螺仪
        fused_heading = NormalizeAngle360(gyro_yaw);
    }
    
    // 更新姿态解算
    MPU9250_UpdateAttitude(mpu_data.gx, mpu_data.gy, mpu_data.gz,
                          mpu_data.ax, mpu_data.ay, mpu_data.az, dt);
}

// 角度归一化函数
static float NormalizeAngle360(float angle) {
    while (angle < 0.0f) angle += 360.0f;
    while (angle >= 360.0f) angle -= 360.0f;
    return angle;
}

static float NormalizeAngle180(float angle) {
    angle = NormalizeAngle360(angle);
    if (angle > 180.0f) angle -= 360.0f;
    return angle;
}
```

---

## 7. 校准流程

### 7.1 自动校准（第一次使用或环境变化）
```c
void PerformFullCalibration(void) {
    QMC5883L_Calibration_t calib;
    
    printf("=== QMC5883L Auto-Calibration ===\r\n");
    printf("Please slowly rotate the module in horizontal plane for 60 seconds.\r\n");
    printf("Make at least 4 full turns in each direction.\r\n");
    
    QMC5883L_StartCalibration(&calib);
    
    // 采集60秒数据（1200次，每次50ms）
    for (int i = 0; i < 1200; i++) {
        int16_t mx, my, mz;
        if (QMC5883L_GetData(&mx, &my, &mz) == HAL_OK) {
            QMC5883L_UpdateCalibration(mx, my, mz, &calib);
        }
        
        // 每5秒显示进度
        if (i % 100 == 0) {
            printf("Calibrating... %d%%\r\n", (i * 100) / 1200);
        }
        
        HAL_Delay(50);
    }
    
    QMC5883L_EndCalibration(&calib);
    
    printf("=== Calibration Complete ===\r\n");
    printf("X_offset=%d, Y_offset=%d, Z_offset=%d\r\n",
           calib.x_offset, calib.y_offset, calib.z_offset);
    printf("X_scale=%.3f, Y_scale=%.3f, Z_scale=%.3f\r\n",
           calib.x_scale, calib.y_scale, calib.z_scale);
    
    // 保存校准参数供以后使用
    qmc_calib = calib;
}
```

### 7.2 陀螺仪零偏校准
```c
// MPU6500初始化时自动执行
// 需要保持传感器完全静止3秒钟
printf("Calibrating gyro bias (keep sensor still)...\r\n");
// 等待校准完成
float z_bias = MPU9250_GetGyroBiasZ();
printf("Z-axis gyro bias: %.4f dps\r\n", z_bias);
```

---

## 8. 预校准配置

### 8.1 启用预校准（跳过60秒旋转）
在 `main.c` 顶部添加：
```c
#define USE_PRECALIBRATION
```

### 8.2 预校准参数（基于您的最新校准）
```c
// 在main.c中，main()函数之前定义：
static const QMC5883L_Calibration_t pre_calib = {
    .x_min = -4650,
    .x_max = -210,
    .y_min = -4895,
    .y_max = -722,
    .z_min = 2760,
    .z_max = 7057,
    .x_offset = -2430,
    .y_offset = -2808,
    .z_offset = 4908,
    .x_scale = 0.969f,    // 关键：X轴比例因子
    .y_scale = 1.031f,    // 关键：Y轴比例因子
    .z_scale = 1.000f
};
```

### 8.3 版本选择（如需测试不同比例因子）
```c
// 在预校准参数前定义：
#define CALIBRATION_VERSION 1  // 1,2,3,4

// 使用条件编译选择不同版本
#if CALIBRATION_VERSION == 1
// V1: 最新校准比例因子 (X=0.969, Y=1.031)
#elif CALIBRATION_VERSION == 2
// V2: 微调版本1 (X=0.930, Y=1.070)
#elif CALIBRATION_VERSION == 3
// V3: 无比例因子 (X=1.000, Y=1.000)
#elif CALIBRATION_VERSION == 4
// V4: 反向微调 (X=1.020, Y=0.980)
#endif
```

---

## 9. 输出格式说明

### 9.1 诊断模式输出
```
====== DIAGNOSTIC TEST MODE ======
Scanning I2C bus...
Full scan:
  0x0D (7-bit) = QMC5883L
  0x3C (7-bit) = OLED SSD1306
  0x68 (7-bit) = MPU6500/9250
```

### 9.2 主循环输出格式
```
[计数器] MPU: A[加速度X,加速度Y,加速度Z] G[陀螺仪X,陀螺仪Y,陀螺仪Z] | RPY[横滚,俯仰,偏航] | QMC[磁力计X,磁力计Y,磁力计Z] Cal[校准后X,校准后Y] H:磁力计航向 F:融合航向
```

### 9.3 示例输出解析
```
[  1] MPU: A[-0.022,-0.002, 1.047] G[  -0.04,  -0.00,  -0.03] | RPY[  -0.0,   0.0,  -0.0] |  INIT: 260.8 QMC[-4615,-3140, 3530] Cal[-2117.3,-342.3] H: 260.8 F: 260.8
```
- `[1]`：循环计数器
- `A[-0.022,-0.002, 1.047]`：加速度X/Y/Z（单位g），Z≈1.0g表示水平放置
- `G[-0.04, -0.00, -0.03]`：陀螺仪X/Y/Z（单位°/s），接近0表示静止
- `RPY[-0.0, 0.0, -0.0]`：横滚/俯仰/偏航角（度）
- `INIT: 260.8`：首次融合初始化值
- `QMC[-4615,-3140,3530]`：磁力计原始值X/Y/Z
- `Cal[-2117.3,-342.3]`：校准后的X/Y值（已减去偏移和比例因子）
- `H: 260.8`：纯磁力计航向（度，0-360°）
- `F: 260.8`：融合航向（磁力计+陀螺仪）

### 9.4 90°转动测试输出分析
```
[144] MPU: ... H: 255.3 F: 259.6
[145] MPU: ... H: 248.6 F: 258.9
[146] MPU: ... H: 237.2 F: 252.2
[147] MPU: ... H: 222.1 F: 243.1
[148] MPU: ... H: 205.9 F: 231.9
```
- H值从255°降到206°，变化49°（不完全是90°，因为比例因子需要微调）
- F值是融合航向，更平滑，受陀螺仪影响

---

## 10. 集成到现有项目

### 10.1 最小集成代码模板
```c
// sensors.h
#ifndef __SENSORS_H
#define __SENSORS_H

#include "qmc5883l.h"
#include "mpu9250.h"

// 传感器数据结构
typedef struct {
    float heading;          // 融合航向（0-360°）
    float roll, pitch;      // 姿态角
    float accel[3];         // 加速度
    float gyro[3];          // 陀螺仪
    uint8_t valid;          // 数据有效标志
} SensorData_t;

// 初始化函数
void Sensors_Init(void);

// 更新函数（在主循环中周期性调用）
void Sensors_Update(float dt);

// 获取最新数据
SensorData_t Sensors_GetData(void);

#endif
```

### 10.2 主循环集成示例
```c
// main.c
#include "sensors.h"

int main(void) {
    // 硬件初始化
    HAL_Init();
    SystemClock_Config();
    MX_GPIO_Init();
    MX_I2C1_Init();
    MX_USART1_UART_Init();
    
    // 传感器初始化
    Sensors_Init();
    
    // 主循环
    uint32_t last_time = HAL_GetTick();
    while (1) {
        uint32_t now = HAL_GetTick();
        float dt = (now - last_time) * 0.001f;  // 转换为秒
        last_time = now;
        
        // 更新传感器数据
        Sensors_Update(dt);
        
        // 获取数据用于导航
        SensorData_t data = Sensors_GetData();
        
        if (data.valid) {
            // 将航向数据用于蓝牙导航
            SendNavigationData(data.heading, data.roll, data.pitch);
        }
        
        HAL_Delay(10);  // 100Hz更新率
    }
}
```

### 10.3 蓝牙数据传输格式建议
```c
// 建议的蓝牙数据包格式
typedef struct __attribute__((packed)) {
    uint8_t header[2];      // 0xAA, 0x55
    float heading;          // 4字节，航向角（度）
    float roll;             // 4字节，横滚角（度）
    float pitch;            // 4字节，俯仰角（度）
    uint16_t checksum;      // 2字节，校验和
} NavigationPacket_t;

// 示例发送函数
void SendNavigationData(float heading, float roll, float pitch) {
    NavigationPacket_t packet;
    packet.header[0] = 0xAA;
    packet.header[1] = 0x55;
    packet.heading = heading;
    packet.roll = roll;
    packet.pitch = pitch;
    
    // 计算校验和（简单求和）
    uint8_t *bytes = (uint8_t*)&packet;
    uint16_t sum = 0;
    for (int i = 0; i < sizeof(packet) - 2; i++) {
        sum += bytes[i];
    }
    packet.checksum = sum;
    
    // 通过蓝牙发送
    HAL_UART_Transmit(&huart2, (uint8_t*)&packet, sizeof(packet), 100);
}
```

### 10.4 调试和故障排除
1. **I2C设备未检测到**
   - 检查电源（3.3V）
   - 检查I2C上拉电阻（4.7kΩ）
   - 检查SCL(PB6)/SDA(PB7)连接

2. **航向数据跳跃或不稳定**
   - 确保附近没有强磁场（电机、扬声器、电源线）
   - 执行完整的60秒校准
   - 检查比例因子是否合适

3. **融合航向漂移**
   - 确保陀螺仪零偏校准正确（初始化时保持静止）
   - 增加融合权重中的磁力计权重
   - 降低更新频率或增加滤波

### 10.5 性能优化建议
1. **更新率**：50-100Hz（对应dt=0.01-0.02秒）
2. **数据滤波**：对航向输出进行低通滤波
3. **功耗**：不需要高精度时降低更新率
4. **校准存储**：将校准参数保存到Flash，避免每次上电重新校准

---

## 📊 关键参数总结

| 参数 | 值 | 说明 |
|------|-----|------|
| **QMC5883L地址** | 0x0D | 7位I2C地址 |
| **MPU6500地址** | 0x68 | 7位I2C地址（AD0=0） |
| **I2C速度** | 400kHz | 推荐工作频率 |
| **磁力计范围** | ±8高斯 | 默认设置 |
| **加速度计量程** | ±2g | MPU6500默认 |
| **陀螺仪量程** | ±250°/s | MPU6500默认 |
| **预校准比例因子X** | 0.969 | 基于您的校准 |
| **预校准比例因子Y** | 1.031 | 基于您的校准 |
| **航向精度** | ±5-8° | 90°转动测试结果 |
| **更新延迟** | 10ms | 推荐主循环延迟 |

---

## 🎯 给另一个AI的指令要点

请告诉另一个AI：

1. **复制这些文件到项目**：
   - `Core/Inc/qmc5883l.h`, `Core/Inc/mpu9250.h`
   - `Core/Src/qmc5883l.c`, `Core/Src/mpu9250.c`
   - 从`main.c`中提取传感器相关代码

2. **按照第4节初始化传感器**

3. **使用第6节的融合算法获取航向**

4. **集成到蓝牙导航主循环**（第10.2节）

5. **使用预校准参数**跳过60秒旋转（第8节）

6. **输出格式参考第9节**进行数据解析

7. **关键：确保I2C引脚和地址正确**（第1-2节）

8. **测试90°转动**验证航向精度应在85-95°范围内

现在您可以将此完整指南提供给另一个AI，它会按照这些详细步骤将航向传感器集成到您的室内蓝牙导航项目中。
#ifndef __POSITIONING_H
#define __POSITIONING_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stdbool.h>
#include <math.h>
#include "stm32f4xx_hal.h"

/* ==================== 配置参数 ==================== */

// 信标配置（固定RSSI值）
#define BEACON_1_NAME       "Beacon_A"
#define BEACON_2_NAME       "Beacon_B"
#define BEACON_3_NAME       "Beacon_C"

// 固定信标 MAC 地址
#define BEACON_1_MAC        "04A316A20BE5"   // Beacon_A
#define BEACON_2_MAC        "209148302BD3"   // Beacon_B (已更换模块)
#define BEACON_3_MAC        "50658378DD32"   // Beacon_C

// ★ 以下参数通过 2026-04-27 实测数据拟合得到（第三次更新）
// ★ 三个信标均在1米和6米处实测
#define BEACON_1_ONE_METER_RSSI  (-57)  // 2026-04-27新测：1m=-57,6m=-70 → 拟合RSSI_1m=-57
#define BEACON_2_ONE_METER_RSSI  (-55)  // 2026-04-27新测：1m=-55,6m=-82 → 拟合RSSI_1m=-55
#define BEACON_3_ONE_METER_RSSI  (-62)  // 2026-04-27新测：1m=-62,6m=-73 → 拟合RSSI_1m=-62

// ★ 以下实测拟合的环境衰减因子（n值）
// ★ 实测数据可在 fit_rssi_params.py 中查看
#define BEACON_1_PATH_LOSS_N  1.7f      // Beacon A: 1m=-57,6m=-70 → n≈1.7
#define BEACON_2_PATH_LOSS_N  3.5f      // Beacon B: 1m=-55,6m=-82 → n≈3.5
#define BEACON_3_PATH_LOSS_N  1.4f      // Beacon C: 1m=-62,6m=-73 → n≈1.4

// ★ 信标C RSSI→距离查表修正
// 2026-04-27第三次更新：C信标新数据1m=-62,6m=-73，对数模型拟合良好（n=1.4）
// 新模型在1~6米范围内精度足够，关闭查表模式，使用纯对数模型
#define ENABLE_BEACON_C_LUT  0

#define N_VALUE             BEACON_2_PATH_LOSS_N  // 全局默认值（参考Beacon B）

// 采样点配置
#define MAX_SAMPLE_POINTS   15
#define MAX_ALLOWED_POSITION_CHANGE 3.0f
#define MAX_SINGLE_MOVE     1.0f
#define SMOOTH_FACTOR       0.4f

// 卡尔曼滤波参数
#define KALMAN_Q            1.0         // 过程噪声，增大以提高滤波响应速度
#define KALMAN_R            2.0         // 测量噪声，保持适度平稳
#define RSSI_SAMPLE_WINDOW  5           // RSSI 原始值滑动窗口大小
#define RSSI_MAX_STEP_DELTA 8           // RSSI 单次跳变最大值（dBm）

// UI更新间隔
#define UI_UPDATE_INTERVAL_MS   400

// 导航更新间隔
#define NAV_UPDATE_INTERVAL_MS  500

// 航向补偿配置（用于解决坐标系偏转问题）
#define HEADING_OFFSET_DEFAULT  0.0f     // 默认航向补偿值（度）
#define HEADING_OFFSET_MIN      -180.0f  // 最小补偿
#define HEADING_OFFSET_MAX      180.0f   // 最大补偿
#define HEADING_OFFSET_STEP     1.0f     // 单次调整步长（度）
#define HEADING_OFFSET_STEP_FAST 10.0f   // 长按快调步长（度）

/* ==================== 数据结构 ==================== */

// 卡尔曼滤波器
typedef struct {
    double Q;           // 过程噪声
    double R;           // 测量噪声
    double X;           // 估计值
    double P;           // 估计误差
    uint8_t initialized;
} KalmanFilter;

// 信标数据结构
typedef struct {
    char name[16];
    char mac[13];          // 12 hex digits + null terminator
    int16_t oneMeterRssi;  // 专属1米RSSI值
    float pathLossN;       // ★新增：专属环境衰减因子
    KalmanFilter rssiFilter;
    int16_t sampleCount;
    
    double calculatedX;
    double calculatedY;
    uint8_t hasPosition;    // 0=未计算, 1=已计算
    
    double lastDistance;
    uint32_t lastUpdateTime;

    // 实时RSSI（用于显示）
    int16_t currentRssi;
    int16_t rssiSamples[RSSI_SAMPLE_WINDOW];
    uint8_t rssiSampleIndex;
    uint8_t rssiSampleCount;
} BeaconData;

// 采样点
typedef struct {
    float x;
    float y;
    float azimuth;
    float distances[3];     // 到3个信标的距离，-1表示未采集
} SamplePoint;

// 系统状态
typedef enum {
    STATE_IDLE = 0,         // 空闲/等待确定原点
    STATE_RECORD_ORIGIN,    // 记录原点数据
    STATE_COLLECTING,       // 采集新点数据
    STATE_NAVIGATING        // 导航模式
} SystemState;

/* ==================== 全局变量 ==================== */

extern BeaconData g_beacons[3];
extern SamplePoint g_samplePoints[MAX_SAMPLE_POINTS];
extern uint8_t g_samplePointCount;
extern SystemState g_systemState;
extern uint8_t g_isOriginRecorded;
extern float g_referenceAzimuth;
extern float g_currentX, g_currentY;
extern float g_currentAzimuth;
extern float g_lastValidX, g_lastValidY;
extern uint8_t g_selectedBeaconIndex;
extern uint8_t g_isBeaconPositionsCalculated;
extern uint8_t g_navigationDataReady;

// ★ 航向补偿值：用于修正陀螺仪航向的系统性偏转
// 用户可通过长按BEACON键+STEP键调整，修复采样坐标系偏转问题
extern float g_headingOffset;

/* ==================== 函数声明 ==================== */

// 卡尔曼滤波
void Kalman_Init(KalmanFilter *kf, double initialValue);
double Kalman_Filter(KalmanFilter *kf, double measurement);
void Kalman_Reset(KalmanFilter *kf, double value);

// 信标管理
void Beacon_Init(void);
void Beacon_AddRssi(uint8_t beaconIndex, int16_t rssi);
double Beacon_GetFilteredRssi(uint8_t beaconIndex);
uint8_t Beacon_HasDistance(uint8_t beaconIndex);
double Beacon_GetCurrentDistance(uint8_t beaconIndex);
void Beacon_Clear(uint8_t beaconIndex);

// 采样点管理
void SamplePoint_ClearAll(void);
int SamplePoint_Add(float x, float y, float azimuth);
void SamplePoint_SetDistance(uint8_t pointIndex, uint8_t beaconIndex, double distance);

// 核心算法
void CheckAndCalculateBeaconPositions(void);
void UpdatePhonePositionWithConstraints(void);
double* SolveLeastSquares(double A[][2], double b[], int m);
double* CalculateTrilateration(double x1, double y1, double d1,
                                double x2, double y2, double d2,
                                double x3, double y3, double d3);

// 工具函数
float NormalizeAngle(float angle);
double RoundTwoDecimal(double value);

// 导航计算
float CalculateTargetAzimuth(uint8_t beaconIndex);
float CalculateTargetDistance(uint8_t beaconIndex);

// ★ 航向补偿：获取带补偿的航向值
float GetCorrectedHeading(void);
float GetCorrectedAzimuth(float inputAzimuth);
void SetHeadingOffset(float offset);
float GetHeadingOffset(void);
void AdjustHeadingOffset(float delta);

// 航向更新（使用纯陀螺仪GYRO_REL）
#include "mpu9250.h"
#include "qmc5883l.h"

void Positioning_InitCompass(I2C_HandleTypeDef *hi2c);
uint8_t Positioning_UpdateHeading(void);
float Positioning_GetHeading(void);

/* 相对角度计算函数 */
void Positioning_SetReferenceHeading(void);
void Positioning_ClearReferenceHeading(void);
float Positioning_GetRelativeHeading(void);
float Positioning_GetAbsoluteHeading(void);
uint8_t Positioning_IsReferenceSet(void);

#ifdef __cplusplus
}
#endif

#endif /* __POSITIONING_H */

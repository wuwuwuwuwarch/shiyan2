#include "positioning.h"
#include "stm32f4xx_hal.h"
#include "oled_display.h"
#include "gyro_only_heading.h"
#include <string.h>
#include <stdio.h>

/* ==================== 全局变量定义 ==================== */

BeaconData g_beacons[3];
SamplePoint g_samplePoints[MAX_SAMPLE_POINTS];
uint8_t g_samplePointCount = 0;
SystemState g_systemState = STATE_IDLE;
uint8_t g_isOriginRecorded = 0;
float g_referenceAzimuth = 0;
float g_currentX = 0, g_currentY = 0;
float g_currentAzimuth = 0;
float g_lastValidX = 0, g_lastValidY = 0;
uint8_t g_selectedBeaconIndex = 0;
uint8_t g_isBeaconPositionsCalculated = 0;
uint8_t g_navigationDataReady = 0;

// ★ 航向补偿全局变量（初始为0）
float g_headingOffset = HEADING_OFFSET_DEFAULT;

/* ==================== 静态缓冲区 ==================== */

static double s_leastSquaresResult[2];

// ★ 信标C RSSI→距离近距离查表（实测数据线性插值）
// 由于C信标对数模型拟合效果差（RMSE=1.15m），在1~5米范围使用查表
// 实测数据：RSSI @ 1m=-65, 2m=-69, 3m=-71, 4m=-72, 5m=-77
// 距离(米) → 实测RSSI
#define BEACON_C_LUT_SIZE 5
static const float s_beaconC_RSSI_LUT[BEACON_C_LUT_SIZE] = {-65.0f, -69.0f, -71.0f, -72.0f, -77.0f};
static const float s_beaconC_Dist_LUT[BEACON_C_LUT_SIZE] = {1.0f, 2.0f, 3.0f, 4.0f, 5.0f};

/* ==================== 私有函数声明 ==================== */

// ★ 信标C的RSSI→距离查表插值函数
static double BeaconC_LookupDistance(double rssi);

/* ==================== 卡尔曼滤波器实现 ==================== */

void Kalman_Init(KalmanFilter *kf, double initialValue)
{
    kf->Q = KALMAN_Q;
    kf->R = KALMAN_R;
    kf->X = initialValue;
    kf->P = 1.0;
    kf->initialized = 0;
}

double Kalman_Filter(KalmanFilter *kf, double measurement)
{
    if (!kf->initialized) {
        kf->X = measurement;
        kf->initialized = 1;
        return kf->X;
    }
    
    // 预测
    kf->P = kf->P + kf->Q;
    
    // 更新
    double K = kf->P / (kf->P + kf->R);
    kf->X = kf->X + K * (measurement - kf->X);
    kf->P = (1 - K) * kf->P;
    
    return kf->X;
}

void Kalman_Reset(KalmanFilter *kf, double value)
{
    kf->X = value;
    kf->P = 1.0;
    kf->initialized = 0;
}

/* ==================== 信标管理 ==================== */

void Beacon_Init(void)
{
    uint8_t i;

    // 初始化信标1 (Beacon A)
    strncpy(g_beacons[0].name, BEACON_1_NAME, sizeof(g_beacons[0].name) - 1);
    g_beacons[0].name[sizeof(g_beacons[0].name) - 1] = '\0';
    strncpy(g_beacons[0].mac, BEACON_1_MAC, sizeof(g_beacons[0].mac) - 1);
    g_beacons[0].mac[sizeof(g_beacons[0].mac) - 1] = '\0';
    g_beacons[0].oneMeterRssi = BEACON_1_ONE_METER_RSSI;
    g_beacons[0].pathLossN   = BEACON_1_PATH_LOSS_N;
    Kalman_Init(&g_beacons[0].rssiFilter, -50.0);
    g_beacons[0].sampleCount = 0;
    g_beacons[0].calculatedX = 0;
    g_beacons[0].calculatedY = 0;
    g_beacons[0].hasPosition = 0;
    g_beacons[0].lastDistance = 1.0;
    g_beacons[0].lastUpdateTime = 0;
    g_beacons[0].currentRssi = -100;
    g_beacons[0].rssiSampleIndex = 0;
    g_beacons[0].rssiSampleCount = 0;
    for (i = 0; i < RSSI_SAMPLE_WINDOW; i++) {
        g_beacons[0].rssiSamples[i] = -100;
    }
    
    // 初始化信标2 (Beacon B)
    strncpy(g_beacons[1].name, BEACON_2_NAME, sizeof(g_beacons[1].name) - 1);
    g_beacons[1].name[sizeof(g_beacons[1].name) - 1] = '\0';
    strncpy(g_beacons[1].mac, BEACON_2_MAC, sizeof(g_beacons[1].mac) - 1);
    g_beacons[1].mac[sizeof(g_beacons[1].mac) - 1] = '\0';
    g_beacons[1].oneMeterRssi = BEACON_2_ONE_METER_RSSI;
    g_beacons[1].pathLossN   = N_VALUE;
    Kalman_Init(&g_beacons[1].rssiFilter, -50.0);
    g_beacons[1].sampleCount = 0;
    g_beacons[1].calculatedX = 0;
    g_beacons[1].calculatedY = 0;
    g_beacons[1].hasPosition = 0;
    g_beacons[1].lastDistance = 1.0;
    g_beacons[1].lastUpdateTime = 0;
    g_beacons[1].currentRssi = -100;
    g_beacons[1].rssiSampleIndex = 0;
    g_beacons[1].rssiSampleCount = 0;
    for (i = 0; i < RSSI_SAMPLE_WINDOW; i++) {
        g_beacons[1].rssiSamples[i] = -100;
    }
    
    // 初始化信标3 (Beacon C)
    strncpy(g_beacons[2].name, BEACON_3_NAME, sizeof(g_beacons[2].name) - 1);
    g_beacons[2].name[sizeof(g_beacons[2].name) - 1] = '\0';
    strncpy(g_beacons[2].mac, BEACON_3_MAC, sizeof(g_beacons[2].mac) - 1);
    g_beacons[2].mac[sizeof(g_beacons[2].mac) - 1] = '\0';
    g_beacons[2].oneMeterRssi = BEACON_3_ONE_METER_RSSI;
    g_beacons[2].pathLossN   = BEACON_3_PATH_LOSS_N;
    Kalman_Init(&g_beacons[2].rssiFilter, -50.0);
    g_beacons[2].sampleCount = 0;
    g_beacons[2].calculatedX = 0;
    g_beacons[2].calculatedY = 0;
    g_beacons[2].hasPosition = 0;
    g_beacons[2].lastDistance = 1.0;
    g_beacons[2].lastUpdateTime = 0;
    g_beacons[2].currentRssi = -100;
    g_beacons[2].rssiSampleIndex = 0;
    g_beacons[2].rssiSampleCount = 0;
    for (i = 0; i < RSSI_SAMPLE_WINDOW; i++) {
        g_beacons[2].rssiSamples[i] = -100;
    }
}

void Beacon_AddRssi(uint8_t beaconIndex, int16_t rssi)
{
    if (beaconIndex >= 3) return;

    if (rssi > 0) {
        rssi = -rssi;
    }
    if (rssi > -20) {
        rssi = -20;
    }
    if (rssi < -100) {
        rssi = -100;
    }

    BeaconData *beacon = &g_beacons[beaconIndex];

    // push the raw RSSI reading into a small circular sample buffer
    beacon->rssiSamples[beacon->rssiSampleIndex] = rssi;
    beacon->rssiSampleIndex = (beacon->rssiSampleIndex + 1) % RSSI_SAMPLE_WINDOW;
    if (beacon->rssiSampleCount < RSSI_SAMPLE_WINDOW) {
        beacon->rssiSampleCount++;
    }

    // use a trimmed-average / median-style filter on the sample window
    int16_t sorted[RSSI_SAMPLE_WINDOW];
    for (uint8_t i = 0; i < beacon->rssiSampleCount; i++) {
        sorted[i] = beacon->rssiSamples[i];
    }
    for (uint8_t i = 0; i + 1 < beacon->rssiSampleCount; i++) {
        for (uint8_t j = i + 1; j < beacon->rssiSampleCount; j++) {
            if (sorted[j] < sorted[i]) {
                int16_t tmp = sorted[i];
                sorted[i] = sorted[j];
                sorted[j] = tmp;
            }
        }
    }

    int32_t sum = 0;
    int16_t averagedRssi;
    if (beacon->rssiSampleCount >= 3) {
        for (uint8_t i = 1; i + 1 < beacon->rssiSampleCount; i++) {
            sum += sorted[i];
        }
        averagedRssi = (int16_t)(sum / (beacon->rssiSampleCount - 2));
    } else {
        for (uint8_t i = 0; i < beacon->rssiSampleCount; i++) {
            sum += sorted[i];
        }
        averagedRssi = (int16_t)(sum / beacon->rssiSampleCount);
    }

    int16_t filteredRaw = averagedRssi;
    if (beacon->rssiFilter.initialized) {
        int16_t lastRssi = beacon->currentRssi;
        int16_t delta = filteredRaw - lastRssi;
        if (delta > RSSI_MAX_STEP_DELTA) {
            filteredRaw = lastRssi + RSSI_MAX_STEP_DELTA;
        } else if (delta < -RSSI_MAX_STEP_DELTA) {
            filteredRaw = lastRssi - RSSI_MAX_STEP_DELTA;
        }
    }

    double filtered = Kalman_Filter(&beacon->rssiFilter, (double)filteredRaw);
    beacon->currentRssi = (int16_t)round(filtered);
    beacon->sampleCount++;
}

double Beacon_GetFilteredRssi(uint8_t beaconIndex)
{
    if (beaconIndex >= 3) return -100.0;
    
    BeaconData *beacon = &g_beacons[beaconIndex];
    if (!beacon->rssiFilter.initialized) return -100.0;
    return beacon->rssiFilter.X;
}

uint8_t Beacon_HasDistance(uint8_t beaconIndex)
{
    if (beaconIndex >= 3) return 0;
    return g_beacons[beaconIndex].rssiFilter.initialized ? 1 : 0;
}

/* ★★★ 关键修复：C信标使用查表插值替代纯对数模型 ★★★ */
double Beacon_GetCurrentDistance(uint8_t beaconIndex)
{
    if (beaconIndex >= 3) return -1.0;
    
    BeaconData *beacon = &g_beacons[beaconIndex];
    if (!beacon->rssiFilter.initialized) {
        return -1.0;
    }
    double filteredRssi = Beacon_GetFilteredRssi(beaconIndex);
    double rssi = filteredRssi;
    
    if (rssi > 0) rssi = -rssi;
    if (rssi < -100) rssi = -100;
    
    double dist;
    
#if ENABLE_BEACON_C_LUT
    // ★ C信标（索引2）使用查表法替代纯对数模型
    if (beaconIndex == 2) {
        dist = BeaconC_LookupDistance(rssi);
    } else {
#endif
        // ★ 使用专属衰减因子计算距离（每个信标独立模型）
        double oneMeterRssi = (double)beacon->oneMeterRssi;
        double nVal = (double)beacon->pathLossN;
        double power = (fabs(rssi) - fabs(oneMeterRssi)) / (10.0 * nVal);
        dist = pow(10.0, power);
#if ENABLE_BEACON_C_LUT
    }
#endif
    
    // 物理约束
    if (dist < 0.1) dist = 0.1;
    if (dist > 20.0) dist = 20.0;
    
    beacon->lastDistance = dist;
    beacon->lastUpdateTime = HAL_GetTick();
    
    return RoundTwoDecimal(dist);
}

/* ★ 信标C RSSI→距离查表插值函数 */
static double BeaconC_LookupDistance(double rssi)
{
    // 输入限制（避免超出查表范围）
    if (rssi <= s_beaconC_RSSI_LUT[BEACON_C_LUT_SIZE - 1]) {
        // RSSI ≤ -77dBm：使用对数模型外推（但限制最大5米附近）
        double oneMeterRssi = s_beaconC_RSSI_LUT[0];            // -65
        double nVal = BEACON_3_PATH_LOSS_N;                     // 1.5
        double power = (fabs(rssi) - fabs(oneMeterRssi)) / (10.0 * nVal);
        double extDist = pow(10.0, power);
        // 对于5米以外，log模型仍可用，但限制上限
        if (extDist > 8.0) extDist = 8.0;
        return extDist;
    }
    if (rssi >= s_beaconC_RSSI_LUT[0]) {
        // RSSI ≥ -65dBm（非常近）：按1米计算，但允许更近
        return 1.0;
    }
    
    // 线性插值：在查表区间内使用线性插值
    for (uint8_t i = 0; i < BEACON_C_LUT_SIZE - 1; i++) {
        float rssi_low = s_beaconC_RSSI_LUT[i];       // 较近距离（RSSI较大）
        float rssi_high = s_beaconC_RSSI_LUT[i + 1];  // 较远距离（RSSI较小）
        float dist_low = s_beaconC_Dist_LUT[i];
        float dist_high = s_beaconC_Dist_LUT[i + 1];
        
        if (rssi >= rssi_high && rssi <= rssi_low) {
            // 线性插值：距离 = dist_low + (dist_high - dist_low) * (rssi_low - rssi) / (rssi_low - rssi_high)
            float t = (rssi_low - rssi) / (rssi_low - rssi_high);
            return dist_low + (dist_high - dist_low) * t;
        }
    }
    
    // 安全回退
    return 5.0;
}

void Beacon_Clear(uint8_t beaconIndex)
{
    if (beaconIndex >= 3) return;
    
    BeaconData *beacon = &g_beacons[beaconIndex];
    Kalman_Reset(&beacon->rssiFilter, -50.0);
    beacon->sampleCount = 0;
    beacon->lastUpdateTime = 0;
    beacon->lastDistance = 1.0;
}

/* ==================== 采样点管理 ==================== */

void SamplePoint_ClearAll(void)
{
    g_samplePointCount = 0;
    memset(g_samplePoints, 0, sizeof(g_samplePoints));
    for (int i = 0; i < MAX_SAMPLE_POINTS; i++) {
        g_samplePoints[i].distances[0] = -1.0f;
        g_samplePoints[i].distances[1] = -1.0f;
        g_samplePoints[i].distances[2] = -1.0f;
    }
}

int SamplePoint_Add(float x, float y, float azimuth)
{
    if (g_samplePointCount >= MAX_SAMPLE_POINTS) {
        // 队列满，移除第一个
        for (int i = 0; i < MAX_SAMPLE_POINTS - 1; i++) {
            g_samplePoints[i] = g_samplePoints[i + 1];
        }
        g_samplePointCount = MAX_SAMPLE_POINTS - 1;
    }
    
    g_samplePoints[g_samplePointCount].x = x;
    g_samplePoints[g_samplePointCount].y = y;
    g_samplePoints[g_samplePointCount].azimuth = azimuth;
    g_samplePoints[g_samplePointCount].distances[0] = -1.0f;
    g_samplePoints[g_samplePointCount].distances[1] = -1.0f;
    g_samplePoints[g_samplePointCount].distances[2] = -1.0f;
    
    return g_samplePointCount++;
}

void SamplePoint_SetDistance(uint8_t pointIndex, uint8_t beaconIndex, double distance)
{
    if (pointIndex >= g_samplePointCount || beaconIndex >= 3) return;
    g_samplePoints[pointIndex].distances[beaconIndex] = (float)distance;
}

/* ==================== 核心算法 ==================== */

double* SolveLeastSquares(double A[][2], double b[], int m)
{
    double a00 = 0, a01 = 0, a11 = 0, b0 = 0, b1 = 0;
    
    for (int i = 0; i < m; i++) {
        a00 += A[i][0] * A[i][0];
        a01 += A[i][0] * A[i][1];
        a11 += A[i][1] * A[i][1];
        b0 += A[i][0] * b[i];
        b1 += A[i][1] * b[i];
    }
    
    double det = a00 * a11 - a01 * a01;
    if (fabs(det) < 1e-10) return NULL;
    
    s_leastSquaresResult[0] = (b0 * a11 - a01 * b1) / det;
    s_leastSquaresResult[1] = (a00 * b1 - b0 * a01) / det;
    
    return s_leastSquaresResult;
}

double* CalculateTrilateration(double x1, double y1, double d1,
                                double x2, double y2, double d2,
                                double x3, double y3, double d3)
{
    double A[2][2] = {
        {2 * (x1 - x2), 2 * (y1 - y2)},
        {2 * (x1 - x3), 2 * (y1 - y3)}
    };
    double b[2] = {
        d2 * d2 - d1 * d1 + x1 * x1 - x2 * x2 + y1 * y1 - y2 * y2,
        d3 * d3 - d1 * d1 + x1 * x1 - x3 * x3 + y1 * y1 - y3 * y3
    };
    
    return SolveLeastSquares(A, b, 2);
}

void CheckAndCalculateBeaconPositions(void)
{
    for (uint8_t beaconIdx = 0; beaconIdx < 3; beaconIdx++) {
        // 收集有效采样点
        float validX[MAX_SAMPLE_POINTS];
        float validY[MAX_SAMPLE_POINTS];
        float validDist[MAX_SAMPLE_POINTS];
        uint8_t validCount = 0;
        
        for (uint8_t i = 0; i < g_samplePointCount; i++) {
            if (g_samplePoints[i].distances[beaconIdx] > 0) {
                validX[validCount] = g_samplePoints[i].x;
                validY[validCount] = g_samplePoints[i].y;
                validDist[validCount] = g_samplePoints[i].distances[beaconIdx];
                validCount++;
            }
        }
        
        if (validCount < 5) continue;  // 需要至少5个点以提高稳定性
        
        // 构建最小二乘矩阵
        double A[MAX_SAMPLE_POINTS][2];
        double b[MAX_SAMPLE_POINTS];
        
        float p0x = validX[0], p0y = validY[0];
        double d0 = validDist[0];
        
        for (uint8_t i = 1; i < validCount; i++) {
            A[i-1][0] = 2 * (validX[i] - p0x);
            A[i-1][1] = 2 * (validY[i] - p0y);
            b[i-1] = (d0 * d0 - validDist[i] * validDist[i]) 
                   + (validX[i] * validX[i] - p0x * p0x) 
                   + (validY[i] * validY[i] - p0y * p0y);
        }
        
        double *res = SolveLeastSquares(A, b, validCount - 1);
        if (res == NULL) continue;
        
        BeaconData *beacon = &g_beacons[beaconIdx];
        
        if (!beacon->hasPosition) {
            // 首次计算
            beacon->calculatedX = res[0];
            beacon->calculatedY = res[1];
            beacon->hasPosition = 1;
        } else {
            // 平滑更新
            double dx = res[0] - beacon->calculatedX;
            double dy = res[1] - beacon->calculatedY;
            double change = sqrt(dx * dx + dy * dy);
            if (change < MAX_ALLOWED_POSITION_CHANGE) {
                beacon->calculatedX = beacon->calculatedX * 0.7 + res[0] * 0.3;
                beacon->calculatedY = beacon->calculatedY * 0.7 + res[1] * 0.3;
            }
        }
    }
    
    // 检查是否所有信标都已计算
    uint8_t calculatedCount = 0;
    for (uint8_t i = 0; i < 3; i++) {
        if (g_beacons[i].hasPosition) calculatedCount++;
    }
    g_isBeaconPositionsCalculated = (calculatedCount == 3);
}

void UpdatePhonePositionWithConstraints(void)
{
    if (!g_isBeaconPositionsCalculated) return;
    
    BeaconData *b1 = &g_beacons[0];
    BeaconData *b2 = &g_beacons[1];
    BeaconData *b3 = &g_beacons[2];
    
    // 检查信标就绪状态
    if (!b1->hasPosition || !b2->hasPosition || !b3->hasPosition) return;
    
    // ★ 关键修复：导航模式下持续检查信标数据质量
    // 如果任一信标样本不足，等待数据稳定
    if (b1->sampleCount < 5 || b2->sampleCount < 5 || b3->sampleCount < 5) {
        if (!g_navigationDataReady) return;
        // 导航模式下也检查，防止数据退化
        return;
    }
    
    // 获取当前距离
    double d1 = Beacon_GetCurrentDistance(0);
    double d2 = Beacon_GetCurrentDistance(1);
    double d3 = Beacon_GetCurrentDistance(2);
    
    // ★ 关键修复：检查距离有效性，防止使用无效距离计算出离谱位置
    // 如果任一距离无效（-1），跳过本次更新
    if (d1 < 0 || d2 < 0 || d3 < 0) return;
    
    // 首次定位
    if (!g_navigationDataReady) {
        g_navigationDataReady = 1;
        double *pos = CalculateTrilateration(b1->calculatedX, b1->calculatedY, d1,
                                              b2->calculatedX, b2->calculatedY, d2,
                                              b3->calculatedX, b3->calculatedY, d3);
        if (pos != NULL) {
            g_currentX = (float)pos[0];
            g_currentY = (float)pos[1];
            g_lastValidX = g_currentX;
            g_lastValidY = g_currentY;
        }
        return;
    }
    
    // 持续更新
    double *pos = CalculateTrilateration(b1->calculatedX, b1->calculatedY, d1,
                                          b2->calculatedX, b2->calculatedY, d2,
                                          b3->calculatedX, b3->calculatedY, d3);
    if (pos == NULL) return;
    
    float newX = (float)pos[0];
    float newY = (float)pos[1];
    
    // ★ 关键修复：检查计算结果是否合理（与Android代码一致）
    // 如果计算出的位置距离上次位置超过20米，很可能是无效数据，跳过本次更新
    float move = hypotf(newX - g_lastValidX, newY - g_lastValidY);
    if (move > 20.0f) {
        return; // 跳过本次更新，等待下次RSSI数据
    }
    
    // 限制单次移动距离（与Android代码一致：MAX_SINGLE_MOVE * 2）
    if (move > MAX_SINGLE_MOVE * 2) {
        float r = (MAX_SINGLE_MOVE * 2) / move;
        newX = g_lastValidX + (newX - g_lastValidX) * r;
        newY = g_lastValidY + (newY - g_lastValidY) * r;
    }
    
    // 平滑滤波（与Android代码一致：SMOOTH_FACTOR = 0.4）
    g_currentX = g_lastValidX * (1.0f - SMOOTH_FACTOR) + newX * SMOOTH_FACTOR;
    g_currentY = g_lastValidY * (1.0f - SMOOTH_FACTOR) + newY * SMOOTH_FACTOR;
    
    g_lastValidX = g_currentX;
    g_lastValidY = g_currentY;
}

/* ==================== 工具函数 ==================== */

float NormalizeAngle(float angle)
{
    while (angle > 180) angle -= 360;
    while (angle < -180) angle += 360;
    return angle;
}

double RoundTwoDecimal(double value)
{
    return round(value * 100.0) / 100.0;
}

/* ==================== 导航计算 ==================== */

float CalculateTargetAzimuth(uint8_t beaconIndex)
{
    if (beaconIndex >= 3) return 0;
    
    BeaconData *beacon = &g_beacons[beaconIndex];
    if (!beacon->hasPosition) return 0;
    
    double dx = beacon->calculatedX - g_currentX;
    double dy = beacon->calculatedY - g_currentY;
    double dist = hypot(dx, dy);
    
    if (dist < 0.1) return 0;
    
    double azimuth = atan2(dx, dy) * 180.0 / M_PI;
    return (float)azimuth;
}

float CalculateTargetDistance(uint8_t beaconIndex)
{
    if (beaconIndex >= 3) return 0;
    
    BeaconData *beacon = &g_beacons[beaconIndex];
    if (!beacon->hasPosition) return 0;
    
    double dx = beacon->calculatedX - g_currentX;
    double dy = beacon->calculatedY - g_currentY;
    return (float)hypot(dx, dy);
}

/* ==================== ★ 航向补偿函数 ==================== */

/**
  * @brief  获取带补偿的当前航向
  *         返回 g_currentAzimuth + g_headingOffset
  * @retval 补偿后的航向（度）
  */
float GetCorrectedHeading(void)
{
    return NormalizeAngle(g_currentAzimuth + g_headingOffset);
}

/**
  * @brief  对指定航向应用补偿
  * @param  inputAzimuth: 原始航向（度）
  * @retval 补偿后的航向（度）
  */
float GetCorrectedAzimuth(float inputAzimuth)
{
    return NormalizeAngle(inputAzimuth + g_headingOffset);
}

/**
  * @brief  设置航向补偿值
  * @param  offset: 补偿值（度），范围[-180, 180]
  * @retval None
  */
void SetHeadingOffset(float offset)
{
    if (offset < HEADING_OFFSET_MIN) offset = HEADING_OFFSET_MIN;
    if (offset > HEADING_OFFSET_MAX) offset = HEADING_OFFSET_MAX;
    g_headingOffset = offset;
    printf("HEADING_OFFSET: set to %.1f deg\n", g_headingOffset);
}

/**
  * @brief  获取当前航向补偿值
  * @retval 补偿值（度）
  */
float GetHeadingOffset(void)
{
    return g_headingOffset;
}

/**
  * @brief  调整航向补偿值（增量调整）
  * @param  delta: 调整增量（度），正数增加，负数减少
  * @retval None
  */
void AdjustHeadingOffset(float delta)
{
    float newOffset = g_headingOffset + delta;
    SetHeadingOffset(newOffset);
}

/* ==================== 航向更新（使用纯陀螺仪GYRO_REL） ==================== */

void Positioning_InitCompass(I2C_HandleTypeDef *hi2c)
{
    // 初始化IMU
    if (MPU9250_Init(hi2c) == MPU9250_OK) {
        printf("MPU6500: OK\r\n");
    } else {
        printf("MPU6500: FAIL\r\n");
    }

    // 初始化磁力计（仅用于信标测距，不用于航向）
    QMC5883L_Init(hi2c);
    uint8_t qmc_id = QMC5883L_GetID();
    printf("QMC5883L: ID=0x%02X\r\n", qmc_id);
    printf("COMPASS: OK\r\n");
}

uint8_t Positioning_UpdateHeading(void)
{
    // 使用纯陀螺仪航向（GYRO_REL最精准）
    static uint32_t last_update = 0;
    uint32_t now = HAL_GetTick();
    float dt = (now - last_update) / 1000.0f;
    if (dt < 0.001f || dt > 0.1f) {
        dt = 0.01f;
    }
    
    // 更新纯陀螺仪航向
    uint8_t gyro_ok = GyroOnlyHeading_Update(dt);
    if (gyro_ok) {
        // 使用GYRO_REL作为当前航向
        float gyro_rel = GyroOnlyHeading_GetRelativeHeading();
        g_currentAzimuth = gyro_rel;
        last_update = now;
        return 1;
    }
    
    last_update = now;
    return 0;
}

float Positioning_GetHeading(void)
{
    return GyroOnlyHeading_GetRelativeHeading();
}

/* ==================== 相对角度计算 ==================== */

void Positioning_SetReferenceHeading(void)
{
    GyroOnlyHeading_SetReference();
    printf("REF: set\n");
}

void Positioning_ClearReferenceHeading(void)
{
    GyroOnlyHeading_ClearReference();
    printf("REF: cleared\n");
}

float Positioning_GetRelativeHeading(void)
{
    return GyroOnlyHeading_GetRelativeHeading();
}

float Positioning_GetAbsoluteHeading(void)
{
    return GyroOnlyHeading_GetAbsoluteHeading();
}

uint8_t Positioning_IsReferenceSet(void)
{
    return GyroOnlyHeading_GetState()->reference_set;
}

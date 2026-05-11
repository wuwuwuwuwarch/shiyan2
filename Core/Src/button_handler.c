#include "button_handler.h"
#include "positioning.h"
#include "oled_display.h"
#include "hm10_ble.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

/* ==================== 静态变量 ==================== */

/* ==================== 按钮索引定义 ==================== */

#define BTN_IDX_POINT       0
#define BTN_IDX_NAV         1
#define BTN_IDX_BEACON      2
#define BTN_IDX_RESET       3
#define BTN_IDX_STEP_INC    4
#define BTN_IDX_STEP_DEC    5

static float s_stepDistance = STEP_DISTANCE_DEFAULT;
static uint32_t s_lastBtnTime[6] = {0};
static uint8_t s_btnState[6] = {0};
static uint32_t s_longPressStart[6] = {0};
static uint8_t s_longPressActive[6] = {0};

// ★ 信标坐标页面切换标志：按RESET进入，再按退出
static uint8_t s_beaconPosPageActive = 0;


static int GetButtonIndex(uint16_t pin, GPIO_TypeDef *port)
{
    if (port == BTN_POINT_PORT && pin == BTN_POINT_PIN) return BTN_IDX_POINT;
    if (port == BTN_NAV_PORT && pin == BTN_NAV_PIN) return BTN_IDX_NAV;
    if (port == BTN_BEACON_PORT && pin == BTN_BEACON_PIN) return BTN_IDX_BEACON;
    if (port == BTN_RESET_PORT && pin == BTN_RESET_PIN) return BTN_IDX_RESET;
    if (port == BTN_STEP_INC_PORT && pin == BTN_STEP_INC_PIN) return BTN_IDX_STEP_INC;
    if (port == BTN_STEP_DEC_PORT && pin == BTN_STEP_DEC_PIN) return BTN_IDX_STEP_DEC;
    return -1;
}

/* ==================== 初始化 ==================== */

void Button_Init(void)
{
    __HAL_RCC_GPIOA_CLK_ENABLE();
    
    GPIO_InitTypeDef GPIO_InitStruct = {0};
    GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    
    GPIO_InitStruct.Pull = GPIO_PULLDOWN;
    GPIO_InitStruct.Pin = BTN_POINT_PIN;
    HAL_GPIO_Init(BTN_POINT_PORT, &GPIO_InitStruct);

    GPIO_InitStruct.Pull = GPIO_PULLUP;
    GPIO_InitStruct.Pin = BTN_NAV_PIN;
    HAL_GPIO_Init(BTN_NAV_PORT, &GPIO_InitStruct);
    
    GPIO_InitStruct.Pin = BTN_BEACON_PIN;
    HAL_GPIO_Init(BTN_BEACON_PORT, &GPIO_InitStruct);
    
    GPIO_InitStruct.Pin = BTN_RESET_PIN;
    HAL_GPIO_Init(BTN_RESET_PORT, &GPIO_InitStruct);
    
    GPIO_InitStruct.Pin = BTN_STEP_INC_PIN;
    HAL_GPIO_Init(BTN_STEP_INC_PORT, &GPIO_InitStruct);
    
    GPIO_InitStruct.Pin = BTN_STEP_DEC_PIN;
    HAL_GPIO_Init(BTN_STEP_DEC_PORT, &GPIO_InitStruct);
    
    s_stepDistance = STEP_DISTANCE_DEFAULT;
}

/* ==================== 按钮检测 ==================== */

uint8_t Button_IsPressed(uint16_t GPIO_Pin, GPIO_TypeDef *GPIO_Port)
{
    GPIO_PinState state = HAL_GPIO_ReadPin(GPIO_Port, GPIO_Pin);
    if (GPIO_Port == BTN_POINT_PORT && GPIO_Pin == BTN_POINT_PIN) {
        return (state == GPIO_PIN_SET);
    }
    return (state == GPIO_PIN_RESET);
}

static uint8_t CheckButtonPress(uint8_t idx, uint16_t pin, GPIO_TypeDef *port)
{
    uint32_t currentTime = HAL_GetTick();
    
    if (Button_IsPressed(pin, port)) {
        if (!s_btnState[idx]) {
            if (currentTime - s_lastBtnTime[idx] > BTN_DEBOUNCE_MS) {
                s_btnState[idx] = 1;
                s_lastBtnTime[idx] = currentTime;
                return 1;
            }
        }
    } else {
        s_btnState[idx] = 0;
        s_lastBtnTime[idx] = currentTime;
    }
    return 0;
}

static void Button_UpdateOriginScanDisplay(void)
{
    char guide[32];
    char status[32];
    uint8_t foundCount = 0;
    for (uint8_t i = 0; i < 3; i++) {
        if (g_beacons[i].sampleCount > 0) {
            foundCount++;
        }
    }
    snprintf(guide, sizeof(guide), "Scanning beacons");
    snprintf(status, sizeof(status), "Points: %u/3", foundCount);

    float forwardDistance = s_stepDistance;
    OLED_ShowNavigationPanel(g_beacons[0].name, Beacon_GetCurrentDistance(0),
                             g_beacons[1].name, Beacon_GetCurrentDistance(1),
                             g_beacons[2].name, Beacon_GetCurrentDistance(2),
                             GetCorrectedHeading(),
                             g_beacons[g_selectedBeaconIndex].name,
                             0.0f,
                             forwardDistance,
                             guide,
                             status);
}

/* ==================== ★ 信标坐标页面刷新 ==================== */
static void Button_RefreshBeaconPosPage(void)
{
    OLED_Clear();
    char buf[32];
    
    OLED_ShowString(0, 0, "== Beacon Pos ==", FONT_SIZE_6x8);
    
    for (uint8_t i = 0; i < 3; i++) {
        if (g_beacons[i].hasPosition) {
            sprintf(buf, "%c:(%.1f,%.1f)", 'A' + i,
                    g_beacons[i].calculatedX,
                    g_beacons[i].calculatedY);
        } else {
            sprintf(buf, "%c: unknown", 'A' + i);
        }
        OLED_ShowString(0, 10 + i * 10, buf, FONT_SIZE_6x8);
    }
    
    // 显示当前位置（采样阶段g_currentX由POINT按钮更新，导航阶段由三边定位更新）
    if (g_samplePointCount > 0 || g_navigationDataReady) {
        sprintf(buf, "Me:(%.1f,%.1f)", g_currentX, g_currentY);
    } else {
        sprintf(buf, "Me: unknown");
    }
    OLED_ShowString(0, 44, buf, FONT_SIZE_6x8);
    
    // ★ 在信标坐标页面底部显示航向补偿值和操作提示
    sprintf(buf, "Off: %+.1f STEP+/-adj", GetHeadingOffset());
    OLED_ShowString(0, 54, buf, FONT_SIZE_6x8);
    OLED_Refresh();
}

/* ==================== 主处理循环 ==================== */

void Button_Process(void)
{
    static uint32_t lastDisplayUpdate = 0;
    uint32_t now = HAL_GetTick();

    // 检查各个按钮
    if (CheckButtonPress(BTN_IDX_POINT, BTN_POINT_PIN, BTN_POINT_PORT)) {
        Button_HandlePoint();
    }
    
    if (CheckButtonPress(BTN_IDX_NAV, BTN_NAV_PIN, BTN_NAV_PORT)) {
        Button_HandleNav();
    }

    if (g_systemState == STATE_RECORD_ORIGIN) {
        if (now - lastDisplayUpdate >= 250) {
            Button_UpdateOriginScanDisplay();
            lastDisplayUpdate = now;
        }
    }
    
    if (CheckButtonPress(BTN_IDX_BEACON, BTN_BEACON_PIN, BTN_BEACON_PORT)) {
        Button_HandleBeacon();
    }
    
    if (CheckButtonPress(BTN_IDX_RESET, BTN_RESET_PIN, BTN_RESET_PORT)) {
        Button_HandleReset();
    }
    
    if (CheckButtonPress(BTN_IDX_STEP_INC, BTN_STEP_INC_PIN, BTN_STEP_INC_PORT)) {
        Button_HandleStepInc();
    }
    
    if (CheckButtonPress(BTN_IDX_STEP_DEC, BTN_STEP_DEC_PIN, BTN_STEP_DEC_PORT)) {
        Button_HandleStepDec();
    }
}

/* ==================== 按钮处理函数 ==================== */

/**
 * 采样点按钮：
 * STATE_IDLE - 开始扫描并确认原点
 * STATE_RECORD_ORIGIN - 记录原点信标数据
 * STATE_COLLECTING - 记录新点
 */
void Button_HandlePoint(void)
{
    switch (g_systemState) {
        case STATE_IDLE:
            // 第一步：开始原点扫描，等待按下第二次确认原点
            {
                float forwardDistance = s_stepDistance;
                OLED_ShowNavigationPanel(g_beacons[0].name, Beacon_GetCurrentDistance(0),
                                         g_beacons[1].name, Beacon_GetCurrentDistance(1),
                                         g_beacons[2].name, Beacon_GetCurrentDistance(2),
                                         GetCorrectedHeading(),
                                         g_beacons[g_selectedBeaconIndex].name,
                                         0.0f,
                                         forwardDistance,
                                         "Scanning beacons",
                                         "Press POINT again");
            }
            HM10_StartScan();
            g_systemState = STATE_RECORD_ORIGIN;
            break;
            
        case STATE_RECORD_ORIGIN:
            // 第二次按下确认原点
            {
                uint8_t readyCount = 0;
                for (uint8_t i = 0; i < 3; i++) {
                    if (g_beacons[i].sampleCount >= 5) readyCount++;
                }

                if (readyCount < 3) {
                    uint8_t foundCount = 0;
                    for (uint8_t j = 0; j < 3; j++) {
                        if (g_beacons[j].sampleCount > 0) foundCount++;
                    }
                    float forwardDistance = s_stepDistance;
                    char status[32];
                    snprintf(status, sizeof(status), "Points: %u/3", foundCount);
                    OLED_ShowNavigationPanel(g_beacons[0].name, Beacon_GetCurrentDistance(0),
                                             g_beacons[1].name, Beacon_GetCurrentDistance(1),
                                             g_beacons[2].name, Beacon_GetCurrentDistance(2),
                                             GetCorrectedHeading(),
                                             g_beacons[g_selectedBeaconIndex].name,
                                             0.0f,
                                             forwardDistance,
                                             "Need more scans",
                                             status);
                    break;
                }

                // 记录原点
                g_referenceAzimuth = g_currentAzimuth;
                SamplePoint_ClearAll();
                int idx = SamplePoint_Add(0, 0, 0);
                for (uint8_t i = 0; i < 3; i++) {
                    double dist = Beacon_GetCurrentDistance(i);
                    SamplePoint_SetDistance(idx, i, dist);
                }
                g_isOriginRecorded = 1;
                g_systemState = STATE_COLLECTING;

                float forwardDistance = s_stepDistance;
                OLED_ShowNavigationPanel(g_beacons[0].name, Beacon_GetCurrentDistance(0),
                                         g_beacons[1].name, Beacon_GetCurrentDistance(1),
                                         g_beacons[2].name, Beacon_GetCurrentDistance(2),
                                         GetCorrectedHeading(),
                                         g_beacons[g_selectedBeaconIndex].name,
                                         0.0f,
                                         forwardDistance,
                                         "Origin recorded",
                                         "Points: 1");
            }
            break;
            
        case STATE_COLLECTING:
            // 第三步及以后：记录新点数据
            if (g_samplePointCount >= MAX_SAMPLE_POINTS) {
                // 队列满，提示
                OLED_Clear();
                OLED_ShowString(0, 0, "Queue Full!", FONT_SIZE_6x8);
                OLED_Refresh();
                return;
            }
            
            // ★★★ 2026-04-27 重大修正：使用当前航向计算新点坐标 ★★★
            // 之前错误地使用了 last->azimuth（上一个点的方位角），
            // 但原点 azimuth 被强制设为 0，导致所有轨迹沿 Y 轴延伸，方向信息丢失。
            // 正确做法：使用当前时刻的航向（compensatedAz）推算位移。
            
            // 1. 计算当前相对航向（与Android一致）
            float relAz = NormalizeAngle(g_currentAzimuth - g_referenceAzimuth);
            float compensatedAz = NormalizeAngle(relAz + g_headingOffset);
            
            // 2. 使用当前补偿后的航向计算新点坐标
            //    航向0°=初始方向（Y正），顺时针为正，东=90°
            //    newX = g_currentX + step * sin(rad)  （东为正）
            //    newY = g_currentY + step * cos(rad)  （北为正）
            float rad = compensatedAz * M_PI / 180.0f;
            float newX = g_currentX + s_stepDistance * sinf(rad);
            float newY = g_currentY + s_stepDistance * cosf(rad);
            
            // 3. 存储采样点（azimuth字段存入补偿后的航向）
            int idx = SamplePoint_Add(newX, newY, compensatedAz);
            
            // 记录当前距离
            for (uint8_t i = 0; i < 3; i++) {
                if (g_beacons[i].sampleCount >= 5) {
                    double dist = Beacon_GetCurrentDistance(i);
                    SamplePoint_SetDistance(idx, i, dist);
                }
            }
            
            // 更新当前位置
            g_currentX = newX;
            g_currentY = newY;
            g_lastValidX = newX;
            g_lastValidY = newY;
            
            // 重新计算信标位置
            CheckAndCalculateBeaconPositions();
            
            {
                float turnAngle = 0.0f;
                if (g_isBeaconPositionsCalculated) {
                    // ★ 关键修复：转向角应使用补偿后的航向
                    float correctedHeading = GetCorrectedHeading();
                    turnAngle = NormalizeAngle(CalculateTargetAzimuth(g_selectedBeaconIndex) - correctedHeading);
                    turnAngle = -turnAngle;   // 反转左右方向
                }
                float forwardDistance = s_stepDistance;
                uint8_t hasDistances = 0;
                if (g_samplePointCount > 0) {
                    for (uint8_t i = 0; i < 3; i++) {
                        if (g_samplePoints[g_samplePointCount - 1].distances[i] > 0) hasDistances++;
                    }
                }
                char status[32];
                if (hasDistances < 3) {
                    sprintf(status, "Pending %u pts", g_samplePointCount);
                } else {
                    sprintf(status, "%u points", g_samplePointCount);
                }
                const char *guide = (g_samplePointCount == 1) ? "Rec Origin" : "Move 2m, mark";
                OLED_ShowNavigationPanel(g_beacons[0].name, Beacon_GetCurrentDistance(0),
                                         g_beacons[1].name, Beacon_GetCurrentDistance(1),
                                         g_beacons[2].name, Beacon_GetCurrentDistance(2),
                                         GetCorrectedHeading(),
                                         g_beacons[g_selectedBeaconIndex].name,
                                         turnAngle,
                                         forwardDistance,
                                         guide,
                                         status);
            }
            break;
            
        case STATE_NAVIGATING:
            // 导航模式下此按钮无效
            break;
    }
}

/**
 * 开始导航按钮
 * 切换到导航模式，开始实时更新位置
 */
void Button_HandleNav(void)
{
    // 检查采样点数量
    if (g_samplePointCount < 5) {
        OLED_Clear();
        char buf[32];
        sprintf(buf, "Need 5 samples");
        OLED_ShowString(0, 0, buf, FONT_SIZE_6x8);
        sprintf(buf, "Have: %u/5", g_samplePointCount);
        OLED_ShowString(0, 16, buf, FONT_SIZE_6x8);
        OLED_Refresh();
        return;
    }
    
    CheckAndCalculateBeaconPositions();
    if (!g_isBeaconPositionsCalculated) {
        OLED_Clear();
        OLED_ShowString(0, 0, "Need 5 valid BLE", FONT_SIZE_6x8);
        OLED_Refresh();
        return;
    }

    if (g_systemState == STATE_NAVIGATING) {
        OLED_Clear();
        OLED_ShowString(0, 0, "Already navigating", FONT_SIZE_6x8);
        OLED_Refresh();
        return;
    }

    g_systemState = STATE_NAVIGATING;
    g_navigationDataReady = 0;
    g_lastValidX = g_currentX;
    g_lastValidY = g_currentY;

    HM10_StartScan();

    float targetAzimuth = CalculateTargetAzimuth(g_selectedBeaconIndex);
    // ★ 关键修复：转向角应使用补偿后的航向
    float correctedHeading = GetCorrectedHeading();
    float turnAngle = NormalizeAngle(targetAzimuth - correctedHeading);
    turnAngle = -turnAngle;   // 反转左右方向
    float forwardDistance = CalculateTargetDistance(g_selectedBeaconIndex);

    uint8_t hasDistances = 0;
    if (g_samplePointCount > 0) {
        for (uint8_t i = 0; i < 3; i++) {
            if (g_samplePoints[g_samplePointCount - 1].distances[i] > 0) hasDistances++;
        }
    }
    char status[32];
    if (hasDistances < 3) {
        sprintf(status, "Pending %u pts", g_samplePointCount);
    } else {
        sprintf(status, "%u points", g_samplePointCount);
    }
    const char *guide = (g_samplePointCount == 1) ? "Rec Origin" : "Move 2m, mark";
    OLED_ShowNavigationPanel(g_beacons[0].name, Beacon_GetCurrentDistance(0),
                             g_beacons[1].name, Beacon_GetCurrentDistance(1),
                             g_beacons[2].name, Beacon_GetCurrentDistance(2),
                             GetCorrectedHeading(),
                             g_beacons[g_selectedBeaconIndex].name,
                             turnAngle,
                             forwardDistance,
                             guide,
                             status);
}

/**
 * ★ BEACON键：恢复原始功能 - 短按切换目标信标（不变）
 */
void Button_HandleBeacon(void)
{
    char buf[32];
    g_selectedBeaconIndex = (g_selectedBeaconIndex + 1) % 3;

    OLED_Clear();
    sprintf(buf, "Target beacon %d", g_selectedBeaconIndex + 1);
    OLED_ShowString(0, 0, buf, FONT_SIZE_6x8);
    if (g_beacons[g_selectedBeaconIndex].hasPosition) {
        sprintf(buf, "B%d:(%.1f,%.1f)", g_selectedBeaconIndex + 1,
                g_beacons[g_selectedBeaconIndex].calculatedX,
                g_beacons[g_selectedBeaconIndex].calculatedY);
    } else {
        sprintf(buf, "B%d position unknown", g_selectedBeaconIndex + 1);
    }
    OLED_ShowString(0, 16, buf, FONT_SIZE_6x8);
    OLED_Refresh();
}

void Button_HandleReset(void)
{
    if (s_beaconPosPageActive) {
        // 已处于信标坐标页面，再次按下RESET退出
        s_beaconPosPageActive = 0;
        // 返回正常导航面板（由主循环的OLED刷新自动恢复）
        return;
    }
    
    // 进入信标坐标页面（此时STEP+/-可调整航向补偿）
    s_beaconPosPageActive = 1;
    Button_RefreshBeaconPosPage();
}

void Button_HandleStepInc(void)
{
    // ★ 如果在信标坐标页面，STEP_INC调整航向补偿值（+1°）
    if (s_beaconPosPageActive) {
        AdjustHeadingOffset(HEADING_OFFSET_STEP);
        Button_RefreshBeaconPosPage();
        return;
    }
    
    s_stepDistance += STEP_DISTANCE_STEP;
    if (s_stepDistance > STEP_DISTANCE_MAX) {
        s_stepDistance = STEP_DISTANCE_MAX;
    }

    char buf[32];
    sprintf(buf, "Step: %.1fm", s_stepDistance);
    OLED_Clear();
    OLED_ShowString(0, 0, "Step distance", FONT_SIZE_6x8);
    OLED_ShowString(0, 16, buf, FONT_SIZE_6x8);
    OLED_Refresh();
}

void Button_HandleStepDec(void)
{
    // ★ 如果在信标坐标页面，STEP_DEC调整航向补偿值（-1°）
    if (s_beaconPosPageActive) {
        AdjustHeadingOffset(-HEADING_OFFSET_STEP);
        Button_RefreshBeaconPosPage();
        return;
    }
    
    s_stepDistance -= STEP_DISTANCE_STEP;
    if (s_stepDistance < STEP_DISTANCE_MIN) {
        s_stepDistance = STEP_DISTANCE_MIN;
    }

    char buf[32];
    sprintf(buf, "Step: %.1fm", s_stepDistance);
    OLED_Clear();
    OLED_ShowString(0, 0, "Step distance", FONT_SIZE_6x8);
    OLED_ShowString(0, 16, buf, FONT_SIZE_6x8);
    OLED_Refresh();
}

uint8_t Button_IsLongPressed(uint16_t GPIO_Pin, GPIO_TypeDef *GPIO_Port)
{
    int idx = GetButtonIndex(GPIO_Pin, GPIO_Port);
    if (idx < 0) {
        return 0;
    }

    if (Button_IsPressed(GPIO_Pin, GPIO_Port)) {
        if (!s_longPressActive[idx]) {
            s_longPressActive[idx] = 1;
            s_longPressStart[idx] = HAL_GetTick();
            return 0;
        }
        if ((HAL_GetTick() - s_longPressStart[idx]) >= BTN_LONG_PRESS_MS) {
            return 1;
        }
    } else {
        s_longPressActive[idx] = 0;
    }
    return 0;
}

float Button_GetStepDistance(void)
{
    return s_stepDistance;
}

void Button_SetStepDistance(float distance)
{
    if (distance < STEP_DISTANCE_MIN) {
        distance = STEP_DISTANCE_MIN;
    } else if (distance > STEP_DISTANCE_MAX) {
        distance = STEP_DISTANCE_MAX;
    }
    s_stepDistance = distance;
}

uint8_t Button_IsBeaconPosPageActive(void)
{
    return s_beaconPosPageActive;
}

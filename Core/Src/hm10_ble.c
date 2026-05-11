#include "hm10_ble.h"
#include "oled_display.h"
#include "positioning.h"
#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include <ctype.h>

/* ==================== 调试和恢复配置 ==================== */

// HM-10 看门狗：如果超过此时间未收到任何数据，认为模块死机
#define HM10_WATCHDOG_TIMEOUT_MS    5000

// HM-10 扫描看门狗：如果超过此时间扫描未完成，强制重启扫描
#define HM10_SCAN_WATCHDOG_MS       5000

// HM-10 最大连续错误次数，超过则触发模块复位
#define HM10_MAX_CONSECUTIVE_ERRORS 5

// HM-10 初始化超时：等待模块响应AT的最大时间
#define HM10_AT_TIMEOUT_MS          2000

// ★ 扫描超时：HM-10 扫描最长等待时间（防止发送AT+DISC?时前一次扫描未完成）
#define HM10_SCAN_TIMEOUT_MS        2000

// ★ RST 后静默时间：MCU 复位后等待 HM-10 稳定再通信
#define HM10_RST_SETTLE_MS          2000

static int CompareIgnoreCase(const char *a, const char *b)
{
    while (*a && *b) {
        char ca = *a;
        char cb = *b;
        if (ca >= 'A' && ca <= 'Z') ca += 'a' - 'A';
        if (cb >= 'A' && cb <= 'Z') cb += 'a' - 'A';
        if (ca != cb) return (int)ca - (int)cb;
        a++;
        b++;
    }
    return (int)(unsigned char)*a - (int)(unsigned char)*b;
}

static int FindSubstringIgnoreCase(const char *haystack, const char *needle)
{
    if (!*needle) return 1;
    size_t needleLen = strlen(needle);
    for (const char *p = haystack; *p; p++) {
        size_t i;
        for (i = 0; i < needleLen; i++) {
            char ca = p[i];
            char cb = needle[i];
            if (ca == '\0') return 0;
            if (ca >= 'A' && ca <= 'Z') ca += 'a' - 'A';
            if (cb >= 'A' && cb <= 'Z') cb += 'a' - 'A';
            if (ca != cb) break;
        }
        if (i == needleLen) return 1;
    }
    return 0;
}

/* ==================== 静态变量 ==================== */

static UART_HandleTypeDef *s_huart = NULL;
static HM10_DeviceFoundCallback s_deviceCallback = NULL;

static uint8_t s_rxBuffer[HM10_RX_BUFFER_SIZE];
static volatile uint16_t s_rxWriteIndex = 0;
static volatile uint16_t s_rxReadIndex = 0;
static volatile uint32_t s_rxOverflowCount = 0;
static char s_lastParsedName[BEACON_NAME_MAX_LEN] = {0};
static volatile uint8_t s_atOkReceived = 0;

static volatile int16_t s_lastParsedRssi = 0;
static volatile uint8_t s_isScanning = 0;
static volatile HM10_ScanState s_scanState = HM10_SCAN_IDLE;
static uint8_t s_lastError = 0;

static uint32_t s_lastScanTime = 0;
static uint32_t s_scanRestartTime = 0;
static uint32_t s_lastRxTime = 0;
static uint8_t s_watchdogTriggered = 0;
static uint8_t s_recoveryInProgress = 0;
static uint32_t s_recoveryStartTime = 0;

static uint8_t s_recoveryAttemptCount = 0;
#define HM10_MAX_RECOVERY_ATTEMPTS 5  // ★ 增加到5次

// ★ 记录 HM-10 的启动时间戳（用于 RST 后静默）
static uint32_t s_bootTime = 0;

static struct {
    char mac[13];
    int8_t rssi;
    char name[BEACON_NAME_MAX_LEN];
    uint8_t hasMac;
    uint8_t hasRssi;
    uint8_t hasName;
} s_currentDevice = {0};

typedef struct {
    char mac[13];
    int8_t rssi;
    uint8_t hasMac;
    uint8_t beaconIndex;
} PendingDevice;

static void PendingDevice_Reset(PendingDevice *dev)
{
    memset(dev, 0, sizeof(*dev));
    dev->beaconIndex = 0xFF;
}

static PendingDevice s_pendingDevice = { .beaconIndex = 0xFF };

static void ProcessHm10Line(char *line)
{
    int start = 0;
    while (line[start] && isspace((unsigned char)line[start])) {
        start++;
    }
    if (start > 0) {
        memmove(line, line + start, strlen(line + start) + 1);
    }

    int end = strlen(line) - 1;
    while (end >= 0 && isspace((unsigned char)line[end])) {
        line[end] = '\0';
        end--;
    }

    if (line[0] == '\0') {
        return;
    }

    if (line[0] == '+') {
        return;
    }

    if (strncmp(line, "OK", 2) == 0) {
        s_atOkReceived = 1;
    }

    HM10_ParseScanData((uint8_t *)line, (uint16_t)strlen(line));
}

static void NormalizeBeaconName(char *name)
{
    int start = 0;
    while (name[start]) {
        unsigned char c = (unsigned char)name[start];
        if (c <= ' ' || c == '"' || c == '\'' || c == '\r' || c == '\n') {
            start++;
        } else {
            break;
        }
    }
    if (start > 0) {
        memmove(name, name + start, strlen(name + start) + 1);
    }

    int end = strlen(name) - 1;
    while (end >= 0) {
        unsigned char c = (unsigned char)name[end];
        if (c <= ' ' || c == '"' || c == '\'' || c == '\r' || c == '\n') {
            name[end] = '\0';
            end--;
        } else {
            break;
        }
    }
}

/* ==================== 底层函数 ==================== */

static void HM10_UART_Send(const char *str)
{
    if (s_huart == NULL) return;
    HAL_UART_Transmit(s_huart, (uint8_t *)str, strlen(str), 100);
}

static void HM10_UART_SendLine(const char *str)
{
    HM10_UART_Send(str);
    HM10_UART_Send("\r\n");
}

/* ==================== 辅助函数 ==================== */

static uint8_t HM10_WaitForOK(uint32_t timeout_ms)
{
    uint32_t start = HAL_GetTick();
    s_atOkReceived = 0;
    while (HAL_GetTick() - start < timeout_ms) {
        if (s_atOkReceived) return 1;
        HAL_Delay(10);
    }
    return s_atOkReceived;
}

static uint8_t HM10_SendATAndWait(const char *cmd, uint32_t timeout_ms)
{
    s_atOkReceived = 0;
    HM10_UART_SendLine(cmd);
    return HM10_WaitForOK(timeout_ms);
}

static void HM10_FlushRxBuffer(void)
{
    if (s_huart != NULL) {
        HAL_UART_Abort_IT(s_huart);
    }
    HAL_Delay(10);
    s_rxWriteIndex = 0;
    s_rxReadIndex = 0;
    s_atOkReceived = 0;
    memset(s_rxBuffer, 0, sizeof(s_rxBuffer));
    if (s_huart != NULL) {
        HAL_UART_Receive_IT(s_huart, &s_rxBuffer[s_rxWriteIndex], 1);
    }
}

/**
  * @brief  发送0x00字节流（唤醒卡死的UART）
  *         在9600波特率下发送多个0x00字节，相当于发送连续BREAK
  *         这可以唤醒HM-10卡死的UART接收器
  */
static void HM10_SendBreakBytes(void)
{
    if (s_huart == NULL) return;
    
    printf("HM10: Sending break bytes...\r\n");
    
    uint8_t breakBuf[32];
    memset(breakBuf, 0x00, sizeof(breakBuf));
    
    // 在9600波特率下发送0x00字节
    // 0x00在UART中是一个start bit(0) + 8 data bits(0) + stop bit(1) = 帧错误
    s_huart->Init.BaudRate = 9600;
    s_huart->Init.WordLength = UART_WORDLENGTH_8B;
    s_huart->Init.StopBits = UART_STOPBITS_1;
    s_huart->Init.Parity = UART_PARITY_NONE;
    s_huart->Init.Mode = UART_MODE_TX_RX;
    s_huart->Init.HwFlowCtl = UART_HWCONTROL_NONE;
    s_huart->Init.OverSampling = UART_OVERSAMPLING_16;
    HAL_UART_Init(s_huart);
    
    for (int i = 0; i < 8; i++) {
        HAL_UART_Transmit(s_huart, breakBuf, sizeof(breakBuf), 500);
        HAL_Delay(20);
    }
    
    // 恢复115200波特率
    s_huart->Init.BaudRate = 115200;
    HAL_UART_Init(s_huart);
    
    printf("HM10: Break bytes sent\r\n");
}

/* ==================== 初始化 ==================== */

uint8_t HM10_Init(UART_HandleTypeDef *huart)
{
    s_bootTime = HAL_GetTick();
    s_huart = huart;
    s_rxWriteIndex = 0;
    s_rxReadIndex = 0;
    s_isScanning = 0;
    s_scanState = HM10_SCAN_IDLE;
    s_lastError = 0;
    s_atOkReceived = 0;
    s_rxOverflowCount = 0;

    printf("HM10: Init starting...\r\n");
    
    // ★★ 1. 强制复位USART2外设（清除所有寄存器状态）
    __HAL_RCC_USART2_FORCE_RESET();
    HAL_Delay(1);
    __HAL_RCC_USART2_RELEASE_RESET();
    HAL_Delay(1);
    
    // ★★ 2. 清除NVIC中USART2的中断挂起位
    HAL_NVIC_ClearPendingIRQ(USART2_IRQn);
    
    // ★★ 3. 先将PA2配置为推挽输出并拉高（防止RST瞬间浮动噪声干扰HM-10）
    GPIO_InitTypeDef GPIO_InitStruct = {0};
    __HAL_RCC_GPIOA_CLK_ENABLE();
    GPIO_InitStruct.Pin = GPIO_PIN_2;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull = GPIO_PULLUP;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_2, GPIO_PIN_SET);  // 保持高电平（UART空闲状态）
    
    // ★★ 4. PA3（RX）也拉高，防止浮动
    GPIO_InitStruct.Pin = GPIO_PIN_3;
    GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
    GPIO_InitStruct.Pull = GPIO_PULLUP;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);
    
    // ★★ 5. 等待HM-10稳定（RST后2000ms不发送任何数据）
    printf("HM10: Settling...\r\n");
    HAL_Delay(HM10_RST_SETTLE_MS);
    
    // ★★ 6. 重新配置为UART功能引脚（带PULLUP）
    GPIO_InitStruct.Pin = GPIO_PIN_2 | GPIO_PIN_3;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull = GPIO_PULLUP;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    GPIO_InitStruct.Alternate = GPIO_AF7_USART2;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);
    
    // ★★ 7. 重新初始化UART 115200
    if (s_huart->Instance != NULL) {
        HAL_UART_DeInit(s_huart);
        HAL_Delay(10);
        HAL_UART_Init(s_huart);
        HAL_Delay(10);
    }

    // 启动UART接收中断
    HAL_UART_Receive_IT(s_huart, &s_rxBuffer[s_rxWriteIndex], 1);

    // ★★ 8. 先快速检测HM-10是否还活着（MCU RST时HM-10不断电）
    // 清空启动时的杂音
    HAL_Delay(500);
    HM10_FlushRxBuffer();

    printf("HM10: Quick probe...\r\n");
    if (HM10_SendATAndWait(HM10_CMD_AT, 500)) {
        printf("HM10: Already alive, skipping full init\r\n");
        
        HM10_SendATAndWait(HM10_CMD_SHOW3, 200);
        HM10_SendATAndWait(HM10_CMD_SCAN_DURATION, 200);
        
        OLED_Clear();
        OLED_ShowString(0, 0, "HM10 Init", FONT_SIZE_6x8);
        OLED_ShowString(10, 16, "Skip", FONT_SIZE_6x8);
        OLED_Refresh();
        HAL_Delay(300);
        return 0;
    }
    
    // ★★ 9. HM-10 不响应，先发0x00字节流尝试唤醒
    printf("HM10: No response, trying break bytes...\r\n");
    HM10_FlushRxBuffer();
    HM10_SendBreakBytes();
    HM10_FlushRxBuffer();
    HAL_Delay(500);
    
    if (HM10_SendATAndWait(HM10_CMD_AT, 500)) {
        printf("HM10: Break recovery OK\r\n");
        HM10_SendATAndWait(HM10_CMD_SHOW3, 200);
        HM10_SendATAndWait(HM10_CMD_SCAN_DURATION, 200);
        OLED_Clear();
        OLED_ShowString(0, 0, "HM10 Init", FONT_SIZE_6x8);
        OLED_ShowString(10, 16, "Break OK", FONT_SIZE_6x8);
        OLED_Refresh();
        HAL_Delay(300);
        return 0;
    }
    
    // ★★ 10. 仍不响应，执行完整初始化（含AT+RESET）
    printf("HM10: Break failed, full init...\r\n");
    HM10_FlushRxBuffer();
    HAL_Delay(200);

    uint8_t at_ok = 0;
    for (uint8_t i = 0; i < 3; i++) {
        if (HM10_SendATAndWait(HM10_CMD_AT, 500)) {
            at_ok = 1;
            break;
        }
        HM10_FlushRxBuffer();
        HAL_Delay(200);
    }
    if (!at_ok) {
        OLED_Clear();
        OLED_ShowString(0, 0, "HM10 Init", FONT_SIZE_6x8);
        OLED_ShowString(10, 16, "AT fail", FONT_SIZE_6x8);
        OLED_Refresh();
        return 1;
    }

    OLED_ShowString(0, 0, "HM10 Init", FONT_SIZE_6x8);
    OLED_ShowString(10, 16, "ROLE...", FONT_SIZE_6x8);
    OLED_Refresh();
    if (!HM10_SendATAndWait(HM10_CMD_ROLE_SET, 500)) {
        OLED_Clear();
        OLED_ShowString(0, 0, "HM10 Init", FONT_SIZE_6x8);
        OLED_ShowString(10, 16, "ROLE fail", FONT_SIZE_6x8);
        OLED_Refresh();
        return 2;
    }

    if (!HM10_SendATAndWait(HM10_CMD_MODE_SET, 500)) {
        OLED_Clear();
        OLED_ShowString(0, 0, "HM10 Init", FONT_SIZE_6x8);
        OLED_ShowString(10, 16, "MODE fail", FONT_SIZE_6x8);
        OLED_Refresh();
        return 3;
    }

    if (!HM10_SendATAndWait(HM10_CMD_IMME_SET, 500)) {
        OLED_Clear();
        OLED_ShowString(0, 0, "HM10 Init", FONT_SIZE_6x8);
        OLED_ShowString(10, 16, "IMME fail", FONT_SIZE_6x8);
        OLED_Refresh();
        return 4;
    }

    HM10_UART_SendLine("AT+RESET");
    HAL_Delay(2000);
    HM10_FlushRxBuffer();
    HAL_Delay(500);

    uint8_t reset_ok = 0;
    for (uint8_t retry = 0; retry < 10; retry++) {
        if (HM10_SendATAndWait(HM10_CMD_AT, 500)) {
            reset_ok = 1;
            break;
        }
        HAL_Delay(200);
    }
    if (!reset_ok) {
        OLED_Clear();
        OLED_ShowString(0, 0, "HM10 Init", FONT_SIZE_6x8);
        OLED_ShowString(10, 16, "RST fail", FONT_SIZE_6x8);
        OLED_Refresh();
        return 5;
    }

    HM10_SendATAndWait(HM10_CMD_SHOW3, 300);
    HM10_SendATAndWait(HM10_CMD_SCAN_DURATION, 300);

    OLED_Clear();
    OLED_ShowString(0, 0, "HM10 Init", FONT_SIZE_6x8);
    OLED_ShowString(10, 16, "Ready", FONT_SIZE_6x8);
    OLED_Refresh();
    HAL_Delay(200);
    return 0;
}

void HM10_DeInit(void)
{
    if (s_huart != NULL) {
        HAL_UART_Abort_IT(s_huart);
    }
    s_isScanning = 0;
    s_scanState = HM10_SCAN_IDLE;
}

/* ==================== 看门狗和恢复 ==================== */

/**
  * @brief  完全重新初始化UART（暴力模式）
  *         使用500ms BREAK + 0x00字节流来唤醒卡死的HM-10
  */
static void HM10_ReinitUART(void)
{
    if (s_huart == NULL) return;
    
    printf("HM10: HARDCORE UART reinit...\r\n");
    
    // 1. 停止UART
    HAL_UART_DeInit(s_huart);
    HAL_Delay(10);
    
    // 2. 强制复位USART2外设
    __HAL_RCC_USART2_FORCE_RESET();
    HAL_Delay(1);
    __HAL_RCC_USART2_RELEASE_RESET();
    HAL_Delay(1);
    
    // 3. 清除NVIC中断挂起
    HAL_NVIC_ClearPendingIRQ(USART2_IRQn);
    
    // 4. PA2配置为推挽输出（低速）
    GPIO_InitTypeDef GPIO_InitStruct = {0};
    __HAL_RCC_GPIOA_CLK_ENABLE();
    
    GPIO_InitStruct.Pin = GPIO_PIN_2;
    GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);
    
    // ★★ 发送500ms低电平脉冲（超长BREAK条件）
    // HM-10的CC2541芯片需要超过1个字符时间的BREAK来复位UART
    // 500ms足够让任何波特率下的UART状态机完全复位
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_2, GPIO_PIN_RESET);
    HAL_Delay(500);
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_2, GPIO_PIN_SET);
    HAL_Delay(50);
    
    // ★★ 再发送一串短脉冲（模拟多个START条件）
    for (int i = 0; i < 10; i++) {
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_2, GPIO_PIN_RESET);
        HAL_Delay(2);
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_2, GPIO_PIN_SET);
        HAL_Delay(2);
    }
    HAL_Delay(20);
    
    // 5. 重新配置为UART功能引脚（带PULLUP）
    GPIO_InitStruct.Pin = GPIO_PIN_2 | GPIO_PIN_3;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull = GPIO_PULLUP;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    GPIO_InitStruct.Alternate = GPIO_AF7_USART2;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);
    
    // 6. 重新初始化UART 115200
    s_huart->Init.BaudRate = 115200;
    s_huart->Init.WordLength = UART_WORDLENGTH_8B;
    s_huart->Init.StopBits = UART_STOPBITS_1;
    s_huart->Init.Parity = UART_PARITY_NONE;
    s_huart->Init.Mode = UART_MODE_TX_RX;
    s_huart->Init.HwFlowCtl = UART_HWCONTROL_NONE;
    s_huart->Init.OverSampling = UART_OVERSAMPLING_16;
    HAL_UART_Init(s_huart);
    HAL_Delay(10);
    
    printf("HM10: HARDCORE reinit done\r\n");
}

/**
  * @brief  HM-10 深度恢复（多阶段）
  */
static uint8_t HM10_DeepRecovery(void)
{
    printf("HM10: Deep recovery %u/%u...\r\n", 
           s_recoveryAttemptCount + 1, HM10_MAX_RECOVERY_ATTEMPTS);
    
    if (s_huart != NULL) {
        HAL_UART_Abort_IT(s_huart);
    }
    s_isScanning = 0;
    s_scanState = HM10_SCAN_IDLE;
    s_atOkReceived = 0;
    
    // ★★ 第一阶段：只尝试AT握手（HM-10可能还活着）
    printf("HM10: Phase 1 - AT handshake...\r\n");
    HM10_FlushRxBuffer();
    
    for (uint8_t retry = 0; retry < 10; retry++) {
        HM10_UART_SendLine(HM10_CMD_AT);
        HAL_Delay(200);
        if (s_atOkReceived) break;
    }
    
    if (s_atOkReceived) {
        printf("HM10: Phase 1 OK - AT handshake\r\n");
        HM10_StartScan();
        return 1;
    }
    
    // ★★ 第二阶段：发送0x00字节流唤醒
    printf("HM10: Phase 2 - Break bytes...\r\n");
    HM10_FlushRxBuffer();
    HM10_ReinitUART();
    HM10_FlushRxBuffer();
    HAL_Delay(500);
    
    for (uint8_t retry = 0; retry < 15; retry++) {
        HM10_UART_SendLine(HM10_CMD_AT);
        HAL_Delay(200);
        if (s_atOkReceived) break;
    }
    
    if (s_atOkReceived) {
        printf("HM10: Phase 2 OK - Break recovery\r\n");
        HM10_UART_SendLine(HM10_CMD_SHOW3);
        HAL_Delay(100);
        HM10_UART_SendLine(HM10_CMD_SCAN_DURATION);
        HAL_Delay(100);
        HM10_StartScan();
        return 1;
    }
    
    // ★★ 第三阶段：AT+RESET
    printf("HM10: Phase 3 - AT+RESET...\r\n");
    HM10_UART_SendLine("AT+RESET");
    HAL_Delay(2000);
    HM10_FlushRxBuffer();
    HAL_Delay(500);
    
    for (uint8_t retry = 0; retry < 10; retry++) {
        HM10_UART_SendLine(HM10_CMD_AT);
        HAL_Delay(200);
        if (s_atOkReceived) break;
    }
    
    if (s_atOkReceived) {
        printf("HM10: Phase 3 OK - AT+RESET\r\n");
        HM10_UART_SendLine(HM10_CMD_SHOW3);
        HAL_Delay(100);
        HM10_UART_SendLine(HM10_CMD_SCAN_DURATION);
        HAL_Delay(100);
        HM10_StartScan();
        return 1;
    }
    
    printf("HM10: Deep recovery FAILED (%u/%u)\r\n", 
           s_recoveryAttemptCount + 1, HM10_MAX_RECOVERY_ATTEMPTS);
    return 0;
}

void HM10_WatchdogCheck(void)
{
    uint32_t now = HAL_GetTick();
    
    if (s_recoveryInProgress) {
        if (now - s_recoveryStartTime > 30000) {
            printf("HM10: Recovery timeout\r\n");
            s_recoveryInProgress = 0;
            s_watchdogTriggered = 0;
            s_recoveryAttemptCount = 0;
        }
        return;
    }
    
    if (s_watchdogTriggered) {
        s_recoveryInProgress = 1;
        s_recoveryStartTime = now;
        
        uint8_t recovered = 0;
        for (s_recoveryAttemptCount = 0; s_recoveryAttemptCount < HM10_MAX_RECOVERY_ATTEMPTS; s_recoveryAttemptCount++) {
            recovered = HM10_DeepRecovery();
            if (recovered) break;
            HAL_Delay(1000);
        }
        
        if (!recovered) {
            printf("HM10: ALL recovery failed!\r\n");
        }
        
        s_watchdogTriggered = 0;
        s_recoveryInProgress = 0;
        s_recoveryAttemptCount = 0;
        s_lastRxTime = HAL_GetTick();
        return;
    }
    
    if (s_lastRxTime > 0 && (now - s_lastRxTime) > HM10_WATCHDOG_TIMEOUT_MS) {
        printf("HM10: Watchdog! No data %lu ms\r\n", 
               (unsigned long)(now - s_lastRxTime));
        s_watchdogTriggered = 1;
        return;
    }
    
    if (s_isScanning && (now - s_lastScanTime) > HM10_SCAN_WATCHDOG_MS) {
        printf("HM10: Scan stuck! %lu ms\r\n",
               (unsigned long)(now - s_lastScanTime));
        s_isScanning = 0;
        s_scanState = HM10_SCAN_IDLE;
        s_scanRestartTime = now;
    }
}

/* ==================== 扫描控制 ==================== */

void HM10_StartScan(void)
{
    // ★ 防止在HM-10稳定前发送命令
    if (s_huart == NULL) return;
    if (s_bootTime > 0 && (HAL_GetTick() - s_bootTime < HM10_RST_SETTLE_MS)) {
        return;
    }
    
    memset(&s_currentDevice, 0, sizeof(s_currentDevice));
    s_isScanning = 1;
    s_scanState = HM10_SCAN_STARTED;
    s_lastScanTime = HAL_GetTick();
    s_scanRestartTime = 0;
    
    HM10_UART_SendLine(HM10_CMD_SCAN);
}

void HM10_StopScan(void)
{
    s_isScanning = 0;
    s_scanState = HM10_SCAN_IDLE;
    HM10_UART_SendLine(HM10_CMD_SCAN_STOP);
}

uint8_t HM10_IsScanning(void)
{
    return s_isScanning;
}

HM10_ScanState HM10_GetScanState(void)
{
    return s_scanState;
}

/* ==================== 数据处理 ==================== */

void HM10_UART_RxCallback(void)
{
    uint16_t nextIndex = (s_rxWriteIndex + 1) % HM10_RX_BUFFER_SIZE;
    if (nextIndex == s_rxReadIndex) {
        s_rxReadIndex = (s_rxReadIndex + 1) % HM10_RX_BUFFER_SIZE;
        s_rxOverflowCount++;
    }

    s_rxWriteIndex = nextIndex;
    s_lastRxTime = HAL_GetTick();
    
    HAL_UART_Receive_IT(s_huart, &s_rxBuffer[s_rxWriteIndex], 1);
}


void HM10_ProcessData(void)
{
    static char streamBuffer[1024];
    static int streamLen = 0;
    const uint32_t maxIterations = HM10_RX_BUFFER_SIZE;
    uint32_t iterCount = 0;

    while (s_rxReadIndex != s_rxWriteIndex && iterCount < maxIterations) {
        uint8_t ch = s_rxBuffer[s_rxReadIndex];
        s_rxReadIndex = (s_rxReadIndex + 1) % HM10_RX_BUFFER_SIZE;
        iterCount++;

        if (streamLen < (int)sizeof(streamBuffer) - 1) {
            streamBuffer[streamLen++] = (char)ch;
        } else {
            streamLen = 0;
        }

        if (ch == '\r' || ch == '\n') {
            if (streamLen > 1) {
                streamBuffer[streamLen] = '\0';
                ProcessHm10Line(streamBuffer);
                streamLen = 0;
            } else {
                streamLen = 0;
            }
        }
    }

    if (iterCount >= maxIterations) {
        s_rxReadIndex = s_rxWriteIndex;
        streamLen = 0;
    }

    if (streamLen > 0 && !s_isScanning) {
        streamBuffer[streamLen] = '\0';
        ProcessHm10Line(streamBuffer);
        streamLen = 0;
    }

    // ★ 使用 HM10_SCAN_TIMEOUT_MS（2000ms）替代原来的1200ms
    if (s_isScanning && (HAL_GetTick() - s_lastScanTime) > HM10_SCAN_TIMEOUT_MS) {
        s_scanState = HM10_SCAN_IDLE;
        s_isScanning = 0;
        s_scanRestartTime = 1;
    }

    if (!s_isScanning && s_scanRestartTime != 0) {
        s_scanRestartTime = 0;
        HM10_StartScan();
    }
}

/* ==================== 解析扫描数据 ==================== */

void HM10_ParseScanData(const uint8_t *data, uint16_t len)
{
    (void)len;
    char *str = (char *)data;

    if (strncmp(str, "OK+DISCS", 8) == 0) {
        PendingDevice_Reset(&s_pendingDevice);
        s_scanState = HM10_SCAN_RECEIVING;
        return;
    }

    if (strncmp(str, "OK+DISCE", 8) == 0) {
        s_scanState = HM10_SCAN_COMPLETE;
        s_isScanning = 0;
        PendingDevice_Reset(&s_pendingDevice);
        if (g_systemState == STATE_RECORD_ORIGIN ||
            g_systemState == STATE_COLLECTING ||
            g_systemState == STATE_NAVIGATING) {
            s_scanRestartTime = 0;
            HM10_StartScan();
        }
        return;
    }

    if ((strncmp(str, "OK+DIS0:", 8) == 0) ||
        (strncmp(str, "OK+DIS1:", 8) == 0) ||
        (strncmp(str, "OK+DIS2:", 8) == 0) ||
        (strncmp(str, "OK+DIS3:", 8) == 0)) {
        char *mac = str + 8;
        int macLen = 0;
        while (*mac && isxdigit((unsigned char)*mac) && macLen < 12) {
            s_pendingDevice.mac[macLen++] = *mac++;
        }
        s_pendingDevice.mac[macLen] = '\0';
        s_pendingDevice.hasMac = 1;
        s_pendingDevice.beaconIndex = 0xFF;
        for (uint8_t i = 0; i < 3; i++) {
            if (CompareIgnoreCase(s_pendingDevice.mac, g_beacons[i].mac) == 0) {
                s_pendingDevice.beaconIndex = i;
                break;
            }
        }
        s_pendingDevice.rssi = 0;

        char *rssiPos = strstr(str, "OK+RSSI:");
        if (!rssiPos) rssiPos = strstr(str, "OK+RSSI=");
        if (rssiPos) {
            int rssi = atoi(rssiPos + 8);
            s_pendingDevice.rssi = (int8_t)rssi;
            s_lastParsedRssi = s_pendingDevice.rssi;
            if (s_pendingDevice.beaconIndex < 3) {
                Beacon_AddRssi(s_pendingDevice.beaconIndex, s_pendingDevice.rssi);
                PendingDevice_Reset(&s_pendingDevice);
                return;
            }
        }
        s_scanState = HM10_SCAN_RECEIVING;
    }

    char *rssiPos = strstr(str, "OK+RSSI:");
    if (!rssiPos) rssiPos = strstr(str, "OK+RSSI=");
    if (rssiPos) {
        int rssi = atoi(rssiPos + 8);
        s_pendingDevice.rssi = (int8_t)rssi;
        s_lastParsedRssi = s_pendingDevice.rssi;
        s_scanState = HM10_SCAN_RECEIVING;
        if (s_pendingDevice.beaconIndex < 3) {
            Beacon_AddRssi(s_pendingDevice.beaconIndex, s_pendingDevice.rssi);
            PendingDevice_Reset(&s_pendingDevice);
        }
        return;
    }

    char *namePos = strstr(str, "NAME:");
    if (!namePos) namePos = strstr(str, "NAME=");
    if (namePos) {
        char rawName[BEACON_NAME_MAX_LEN];
        char *nameStart = namePos + 5;
        if (*nameStart == ':' || *nameStart == '=') {
            nameStart++;
        }
        while (*nameStart == ' ') {
            nameStart++;
        }
        strncpy(rawName, nameStart, BEACON_NAME_MAX_LEN - 1);
        rawName[BEACON_NAME_MAX_LEN - 1] = '\0';
        NormalizeBeaconName(rawName);

        strncpy(s_lastParsedName, rawName, BEACON_NAME_MAX_LEN - 1);
        s_lastParsedName[BEACON_NAME_MAX_LEN - 1] = '\0';

        if (s_pendingDevice.hasMac) {
            if (s_pendingDevice.beaconIndex < 3) {
                Beacon_AddRssi(s_pendingDevice.beaconIndex, s_pendingDevice.rssi);
            } else if (strncmp(rawName, "Beacon_", 7) == 0) {
                for (uint8_t i = 0; i < 3; i++) {
                    if (CompareIgnoreCase(rawName, g_beacons[i].name) == 0 ||
                        FindSubstringIgnoreCase(rawName, g_beacons[i].name)) {
                        Beacon_AddRssi(i, s_pendingDevice.rssi);
                        break;
                    }
                }
            }
            PendingDevice_Reset(&s_pendingDevice);
        }

        s_scanState = HM10_SCAN_RECEIVING;
        return;
    }

    s_scanState = HM10_SCAN_RECEIVING;
}

/* ==================== 命令发送 ==================== */

uint32_t HM10_GetRxByteCount(void) { return 0; }
uint32_t HM10_GetRxLineCount(void) { return 0; }
uint32_t HM10_GetRxOverflowCount(void) { return s_rxOverflowCount; }
uint32_t HM10_GetLastParsedRssi(void) { return (uint32_t)s_lastParsedRssi; }

const char *HM10_GetLastParsedName(void) { return s_lastParsedName; }
const char *HM10_GetDebugMessage(void) { return "OK"; }

void HM10_SendCommand(const char *cmd) { HM10_UART_SendLine(cmd); }

void HM10_SendData(const uint8_t *data, uint16_t len)
{
    if (s_huart == NULL) return;
    HAL_UART_Transmit(s_huart, (uint8_t *)data, len, 100);
}

/* ==================== 回调设置 ==================== */

void HM10_SetDeviceFoundCallback(HM10_DeviceFoundCallback callback)
{
    s_deviceCallback = callback;
}

/* ==================== 错误处理 ==================== */

uint8_t HM10_GetLastError(void) { return s_lastError; }

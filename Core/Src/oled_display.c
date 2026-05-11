#include "oled_display.h"
#include "positioning.h"
#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include <math.h>

/* ==================== 字库 ==================== */

// 6x8 ASCII字库
static const uint8_t F6x8[][6] = {
    {0x00,0x00,0x00,0x00,0x00,0x00},// sp
    {0x00,0x00,0x2f,0x00,0x00,0x00},// !
    {0x00,0x07,0x00,0x07,0x00,0x00},// "
    {0x14,0x7f,0x14,0x7f,0x14,0x00},// #
    {0x24,0x2a,0x7f,0x2a,0x12,0x00},// $
    {0x62,0x64,0x08,0x13,0x23,0x00},// %
    {0x36,0x49,0x55,0x22,0x50,0x00},// &
    {0x00,0x05,0x03,0x00,0x00,0x00},// '
    {0x00,0x1c,0x22,0x41,0x00,0x00},// (
    {0x00,0x41,0x22,0x1c,0x00,0x00},// )
    {0x14,0x08,0x3e,0x08,0x14,0x00},// *
    {0x08,0x08,0x3e,0x08,0x08,0x00},// +
    {0x00,0x50,0x30,0x00,0x00,0x00},// ,
    {0x08,0x08,0x08,0x08,0x08,0x00},// -
    {0x00,0x60,0x60,0x00,0x00,0x00},// .
    {0x20,0x10,0x08,0x04,0x02,0x00},// /
    {0x3e,0x51,0x49,0x45,0x3e,0x00},// 0
    {0x00,0x42,0x7f,0x40,0x00,0x00},// 1
    {0x42,0x61,0x51,0x49,0x46,0x00},// 2
    {0x21,0x41,0x45,0x4b,0x31,0x00},// 3
    {0x18,0x14,0x12,0x7f,0x10,0x00},// 4
    {0x27,0x45,0x45,0x45,0x39,0x00},// 5
    {0x3c,0x4a,0x49,0x49,0x30,0x00},// 6
    {0x01,0x71,0x09,0x05,0x03,0x00},// 7
    {0x36,0x49,0x49,0x49,0x36,0x00},// 8
    {0x06,0x49,0x49,0x29,0x1e,0x00},// 9
    {0x00,0x36,0x36,0x00,0x00,0x00},// :
    {0x00,0x56,0x36,0x00,0x00,0x00},// ;
    {0x08,0x14,0x22,0x41,0x00,0x00},// <
    {0x14,0x14,0x14,0x14,0x14,0x00},// =
    {0x00,0x41,0x22,0x14,0x08,0x00},// >
    {0x02,0x01,0x51,0x09,0x06,0x00},// ?
    {0x32,0x49,0x79,0x41,0x3e,0x00},// @
    {0x7e,0x11,0x11,0x11,0x7e,0x00},// A
    {0x7f,0x49,0x49,0x49,0x36,0x00},// B
    {0x3e,0x41,0x41,0x41,0x22,0x00},// C
    {0x7f,0x41,0x41,0x22,0x1c,0x00},// D
    {0x7f,0x49,0x49,0x49,0x41,0x00},// E
    {0x7f,0x09,0x09,0x09,0x01,0x00},// F
    {0x3e,0x41,0x49,0x49,0x7a,0x00},// G
    {0x7f,0x08,0x08,0x08,0x7f,0x00},// H
    {0x00,0x41,0x7f,0x41,0x00,0x00},// I
    {0x20,0x40,0x41,0x3f,0x01,0x00},// J
    {0x7f,0x08,0x14,0x22,0x41,0x00},// K
    {0x7f,0x40,0x40,0x40,0x40,0x00},// L
    {0x7f,0x02,0x0c,0x02,0x7f,0x00},// M
    {0x7f,0x04,0x08,0x10,0x7f,0x00},// N
    {0x3e,0x41,0x41,0x41,0x3e,0x00},// O
    {0x7f,0x09,0x09,0x09,0x06,0x00},// P
    {0x3e,0x41,0x51,0x21,0x5e,0x00},// Q
    {0x7f,0x09,0x19,0x29,0x46,0x00},// R
    {0x46,0x49,0x49,0x49,0x31,0x00},// S
    {0x01,0x01,0x7f,0x01,0x01,0x00},// T
    {0x3f,0x40,0x40,0x40,0x3f,0x00},// U
    {0x1f,0x20,0x40,0x20,0x1f,0x00},// V
    {0x3f,0x40,0x38,0x40,0x3f,0x00},// W
    {0x63,0x14,0x08,0x14,0x63,0x00},// X
    {0x07,0x08,0x70,0x08,0x07,0x00},// Y
    {0x61,0x51,0x49,0x45,0x43,0x00},// Z
    {0x00,0x7f,0x41,0x41,0x00,0x00},// [
    {0x02,0x04,0x08,0x10,0x20,0x00},// "\"
    {0x00,0x41,0x41,0x7f,0x00,0x00},// ]
    {0x04,0x02,0x01,0x02,0x04,0x00},// ^
    {0x40,0x40,0x40,0x40,0x40,0x00},// _
    {0x00,0x01,0x02,0x04,0x00,0x00},// `
    {0x20,0x54,0x54,0x54,0x78,0x00},// a
    {0x7f,0x48,0x44,0x44,0x38,0x00},// b
    {0x38,0x44,0x44,0x44,0x20,0x00},// c
    {0x38,0x44,0x44,0x48,0x7f,0x00},// d
    {0x38,0x54,0x54,0x54,0x18,0x00},// e
    {0x08,0x7e,0x09,0x01,0x02,0x00},// f
    {0x0c,0x52,0x52,0x52,0x3e,0x00},// g
    {0x7f,0x08,0x04,0x04,0x78,0x00},// h
    {0x00,0x44,0x7d,0x40,0x00,0x00},// i
    {0x20,0x40,0x44,0x3d,0x00,0x00},// j
    {0x7f,0x10,0x28,0x44,0x00,0x00},// k
    {0x00,0x41,0x7f,0x40,0x00,0x00},// l
    {0x7c,0x04,0x18,0x04,0x78,0x00},// m
    {0x7c,0x08,0x04,0x04,0x78,0x00},// n
    {0x38,0x44,0x44,0x44,0x38,0x00},// o
    {0x7c,0x14,0x14,0x14,0x08,0x00},// p
    {0x08,0x14,0x14,0x18,0x7c,0x00},// q
    {0x7c,0x08,0x04,0x04,0x08,0x00},// r
    {0x48,0x54,0x54,0x54,0x20,0x00},// s
    {0x04,0x3f,0x44,0x40,0x20,0x00},// t
    {0x3c,0x40,0x40,0x20,0x7c,0x00},// u
    {0x1c,0x20,0x40,0x20,0x1c,0x00},// v
    {0x3c,0x40,0x30,0x40,0x3c,0x00},// w
    {0x44,0x28,0x10,0x28,0x44,0x00},// x
    {0x0c,0x50,0x50,0x50,0x3c,0x00},// y
    {0x44,0x64,0x54,0x4c,0x44,0x00},// z
    {0x00,0x08,0x36,0x41,0x00,0x00},// {
    {0x00,0x00,0x7f,0x00,0x00,0x00},// |
    {0x00,0x41,0x36,0x08,0x00,0x00},// }
    {0x10,0x08,0x08,0x10,0x08,0x00},// ~
};

/* ==================== 静态变量 ==================== */

static I2C_HandleTypeDef *s_hi2c = NULL;

/* ==================== 底层函数 ==================== */

static void OLED_WriteByte(uint8_t data, uint8_t cmd)
{
    uint8_t buf[2] = {cmd, data};
    HAL_StatusTypeDef ret = HAL_ERROR;
    for (int attempt = 0; attempt < 3; attempt++) {
        ret = HAL_I2C_Master_Transmit(s_hi2c, OLED_ADDR, buf, 2, 100);
        if (ret == HAL_OK) {
            return;
        }
        HAL_Delay(1);
    }
    (void)ret;
}

static void OLED_SetPos(uint8_t x, uint8_t y)
{
    // SH1106 内部显存宽度为 132 列，但可见区域为 128 列。
    // 这里将列起始地址偏移 2 列，使绘制的 128 列数据对准可见区域。
    x += 2;
    OLED_WriteByte(0xB0 + y, OLED_CMD);
    OLED_WriteByte(((x & 0xF0) >> 4) | 0x10, OLED_CMD);
    OLED_WriteByte((x & 0x0F) | 0x00, OLED_CMD);
}

/* ==================== 初始化 ==================== */

uint8_t OLED_GRAM[8][128];

uint8_t OLED_Init(I2C_HandleTypeDef *hi2c)
{
    s_hi2c = hi2c;
    
    HAL_Delay(100);  // 等待OLED上电
    
    // SH1106 初始化序列：必须在显示控制之前设置列偏移，适配 132 列显存到 128 列可见区域。
    OLED_WriteByte(0xAE, OLED_CMD);  // 关闭显示
    OLED_WriteByte(0x02, OLED_CMD);  // 设置低列起始地址 = 2
    OLED_WriteByte(0x10, OLED_CMD);  // 设置高列起始地址 = 0
    OLED_WriteByte(0x40, OLED_CMD);  // 设置显示起始行 = 0
    OLED_WriteByte(0xB0, OLED_CMD);  // 设置页地址 = 0
    OLED_WriteByte(0x81, OLED_CMD);  // 设置对比度
    OLED_WriteByte(0xCF, OLED_CMD);
    OLED_WriteByte(0xA1, OLED_CMD);  // 设置段重映射（根据数据手册示例）
    OLED_WriteByte(0xA6, OLED_CMD);  // 正常显示
    OLED_WriteByte(0xA8, OLED_CMD);  // 设置多路复用
    OLED_WriteByte(0x3F, OLED_CMD);
    OLED_WriteByte(0xAD, OLED_CMD);  // DC-DC 电荷泵控制
    OLED_WriteByte(0x8B, OLED_CMD);  // 内部 DC-DC 启用
    OLED_WriteByte(0x33, OLED_CMD);  // 设置电荷泵输出电压 = 9.0V
    OLED_WriteByte(0xC8, OLED_CMD);  // 设置COM扫描方向（根据数据手册示例）
    OLED_WriteByte(0xD3, OLED_CMD);  // 设置显示偏移
    OLED_WriteByte(0x00, OLED_CMD);  // 显示偏移 = 0
    OLED_WriteByte(0xD5, OLED_CMD);  // 设置时钟分频/振荡
    OLED_WriteByte(0x80, OLED_CMD);
    OLED_WriteByte(0xD9, OLED_CMD);  // 设置预充电周期
    OLED_WriteByte(0x1F, OLED_CMD);
    OLED_WriteByte(0xDA, OLED_CMD);  // 设置COM引脚配置
    OLED_WriteByte(0x12, OLED_CMD);
    OLED_WriteByte(0xDB, OLED_CMD);  // 设置VCOM反选电平
    OLED_WriteByte(0x40, OLED_CMD);
    OLED_WriteByte(0xAF, OLED_CMD);  // 开启显示
    
    OLED_Clear();
    OLED_Refresh();
    
    return 0;
}

void OLED_Clear(void)
{
    memset(OLED_GRAM, 0, sizeof(OLED_GRAM));
}

void OLED_Refresh(void)
{
    for (uint8_t i = 0; i < 8; i++) {
        OLED_SetPos(0, i);
        for (uint8_t n = 0; n < 128; n++) {
            OLED_WriteByte(OLED_GRAM[i][n], OLED_DATA);
        }
    }
}

/* ==================== 基本绘图 ==================== */

void OLED_DrawPoint(uint8_t x, uint8_t y, uint8_t t)
{
    if (x >= OLED_WIDTH || y >= OLED_HEIGHT) return;
    uint8_t pos = y / 8;
    uint8_t bit = y % 8;
    if (t) {
        OLED_GRAM[pos][x] |= (1 << bit);
    } else {
        OLED_GRAM[pos][x] &= ~(1 << bit);
    }
}

void OLED_DrawLine(uint8_t x1, uint8_t y1, uint8_t x2, uint8_t y2)
{
    int dx = abs(x2 - x1), sx = x1 < x2 ? 1 : -1;
    int dy = -abs(y2 - y1), sy = y1 < y2 ? 1 : -1;
    int err = dx + dy;
    
    while (1) {
        OLED_DrawPoint(x1, y1, 1);
        if (x1 == x2 && y1 == y2) break;
        int e2 = 2 * err;
        if (e2 >= dy) { err += dy; x1 += sx; }
        if (e2 <= dx) { err += dx; y1 += sy; }
    }
}

void OLED_DrawRectangle(uint8_t x1, uint8_t y1, uint8_t x2, uint8_t y2)
{
    for (uint8_t x = x1; x <= x2; x++) {
        OLED_DrawPoint(x, y1, 1);
        OLED_DrawPoint(x, y2, 1);
    }
    for (uint8_t y = y1; y <= y2; y++) {
        OLED_DrawPoint(x1, y, 1);
        OLED_DrawPoint(x2, y, 1);
    }
}

void OLED_DrawCircle(uint8_t x, uint8_t y, uint8_t r)
{
    int16_t f = 1 - r;
    int16_t ddF_x = 1;
    int16_t ddF_y = -2 * r;
    int16_t x0 = 0;
    int16_t y0 = r;
    
    OLED_DrawPoint(x, y + r, 1);
    OLED_DrawPoint(x, y - r, 1);
    OLED_DrawPoint(x + r, y, 1);
    OLED_DrawPoint(x - r, y, 1);
    
    while (x0 < y0) {
        if (f >= 0) {
            y0--;
            ddF_y += 2;
            f += ddF_y;
        }
        x0++;
        ddF_x += 2;
        f += ddF_x;
        
        OLED_DrawPoint(x + x0, y + y0, 1);
        OLED_DrawPoint(x - x0, y + y0, 1);
        OLED_DrawPoint(x + x0, y - y0, 1);
        OLED_DrawPoint(x - x0, y - y0, 1);
        OLED_DrawPoint(x + y0, y + x0, 1);
        OLED_DrawPoint(x - y0, y + x0, 1);
        OLED_DrawPoint(x + y0, y - x0, 1);
        OLED_DrawPoint(x - y0, y - x0, 1);
    }
}

/* ==================== 字符显示 ==================== */

void OLED_ShowChar(uint8_t x, uint8_t y, uint8_t chr, uint8_t size)
{
    (void)size;
    uint8_t c = chr - ' ';
    if (x > OLED_WIDTH - 6 || y > OLED_HEIGHT - 8) return;
    
    for (uint8_t i = 0; i < 6; i++) {
        uint8_t d = F6x8[c][i];
        for (uint8_t j = 0; j < 8; j++) {
            OLED_DrawPoint(x + i, y + j, (d >> j) & 0x01);
        }
    }
}

void OLED_ShowString(uint8_t x, uint8_t y, const char *str, uint8_t size)
{
    while (*str) {
        OLED_ShowChar(x, y, (uint8_t)*str, size);
        x += 6;
        str++;
    }
}

void OLED_ShowNumber(uint8_t x, uint8_t y, int32_t num, uint8_t len, uint8_t size)
{
    char buf[12];
    sprintf(buf, "%*ld", len, num);
    OLED_ShowString(x, y, buf, size);
}

static int RoundFloatToInt(float value)
{
    if (value >= 0.0f) {
        return (int)(value + 0.5f);
    }
    return (int)(value - 0.5f);
}

static void FormatFloat1(char *buf, float value)
{
    int neg = (value < 0.0f);
    if (neg) {
        value = -value;
    }
    int integer = (int)value;
    int frac = (int)((value - (float)integer) * 10.0f + 0.5f);
    if (frac >= 10) {
        integer += 1;
        frac = 0;
    }
    if (neg) {
        sprintf(buf, "-%d.%d", integer, frac);
    } else {
        sprintf(buf, "%d.%d", integer, frac);
    }
}

static void FormatDistanceForDisplay(char *buf, float distance)
{
    if (distance < 0.0f) {
        strcpy(buf, "N/A");
    } else {
        FormatFloat1(buf, distance);
    }
}

static void FormatFloat2(char *buf, float value)
{
    int neg = (value < 0.0f);
    if (neg) {
        value = -value;
    }
    int integer = (int)value;
    int frac = (int)((value - (float)integer) * 100.0f + 0.5f);
    if (frac >= 100) {
        integer += 1;
        frac -= 100;
    }
    if (neg) {
        sprintf(buf, "-%d.%02d", integer, frac);
    } else {
        sprintf(buf, "%d.%02d", integer, frac);
    }
}

static void FormatSignedInt(char *buf, float value)
{
    int rounded = RoundFloatToInt(value);
    if (rounded >= 0) {
        sprintf(buf, "+%d", rounded);
    } else {
        sprintf(buf, "%d", rounded);
    }
}

void OLED_ShowFloat(uint8_t x, uint8_t y, float num, uint8_t size)
{
    char buf[16];
    FormatFloat1(buf, num);
    OLED_ShowString(x, y, buf, size);
}

static void GetShortBeaconName(const char *src, char *dst, size_t len)
{
    if (!src || !dst || len == 0) return;
    dst[0] = '\0';

    if (strncmp(src, "Beacon_", 7) == 0 && src[7] != '\0') {
        dst[0] = src[7];
        dst[1] = '\0';
        return;
    }

    const char *underscore = strrchr(src, '_');
    if (underscore && underscore[1] != '\0') {
        dst[0] = underscore[1];
        dst[1] = '\0';
        return;
    }

    if (strlen(src) == 1) {
        dst[0] = src[0];
        dst[1] = '\0';
        return;
    }

    dst[0] = src[0];
    dst[1] = '\0';
}

/* ==================== 界面显示 ==================== */

void OLED_ShowStatus(const char *status)
{
    OLED_ShowString(0, 0, (char *)status, FONT_SIZE_6x8);
}

void OLED_ShowDistance(uint8_t beaconIndex, float distance)
{
    char buf[32];
    char distanceStr[16];
    FormatFloat1(distanceStr, distance);
    sprintf(buf, "B%d:%sm", beaconIndex + 1, distanceStr);
    OLED_ShowString(0, 16 + beaconIndex * 10, buf, FONT_SIZE_6x8);
}

void OLED_ShowAngle(float relativeAngle, float targetAngle)
{
    char buf[32];
    char turnStr[16];
    FormatSignedInt(turnStr, NormalizeAngle(targetAngle - relativeAngle));
    sprintf(buf, "Turn:%s", turnStr);
    OLED_ShowString(64, 16, buf, FONT_SIZE_6x8);
    sprintf(buf, "Dir:%d", RoundFloatToInt(relativeAngle));
    OLED_ShowString(64, 26, buf, FONT_SIZE_6x8);
}

void OLED_ShowBeaconInfo(uint8_t beaconIndex, float distance, float angle)
{
    OLED_Clear();
    char buf[32];
    char distanceStr[16];
    char angleStr[16];
    char turnStr[16];

    sprintf(buf, "Beacon %d", beaconIndex + 1);
    OLED_ShowString(40, 0, buf, FONT_SIZE_6x8);
    
    FormatFloat2(distanceStr, distance);
    sprintf(buf, "Dist: %sm", distanceStr);
    OLED_ShowString(0, 16, buf, FONT_SIZE_6x8);
    
    FormatFloat1(angleStr, angle);
    sprintf(buf, "Angle: %s", angleStr);
    OLED_ShowString(0, 28, buf, FONT_SIZE_6x8);
    
    FormatSignedInt(turnStr, NormalizeAngle(angle - Positioning_GetRelativeHeading()));
    sprintf(buf, "Turn: %s", turnStr);
    OLED_ShowString(0, 40, buf, FONT_SIZE_6x8);
    
    OLED_Refresh();
}

void OLED_ShowNavigationInfo(float distance, float turnAngle)
{
    OLED_Clear();
    OLED_ShowString(30, 0, "NAVIGATION", FONT_SIZE_6x8);
    
    char buf[32];
    char distanceStr[16];
    char turnStr[16];

    FormatFloat2(distanceStr, distance);
    sprintf(buf, "Dist: %sm", distanceStr);
    OLED_ShowString(0, 16, buf, FONT_SIZE_6x8);
    
    FormatSignedInt(turnStr, turnAngle);
    sprintf(buf, "Turn: %s", turnStr);
    OLED_ShowString(0, 28, buf, FONT_SIZE_6x8);
    
    if (turnAngle > 15) {
        OLED_ShowString(80, 28, ">>", FONT_SIZE_6x8);
    } else if (turnAngle < -15) {
        OLED_ShowString(80, 28, "<<", FONT_SIZE_6x8);
    } else {
        OLED_ShowString(80, 28, "^^", FONT_SIZE_6x8);
    }
    
    sprintf(buf, "Points:%d", g_samplePointCount);
    OLED_ShowString(0, 40, buf, FONT_SIZE_6x8);
    
    sprintf(buf, "B:%d", g_selectedBeaconIndex + 1);
    OLED_ShowString(100, 40, buf, FONT_SIZE_6x8);
    
    OLED_Refresh();
}

void OLED_ShowNavigationPanel(const char *beaconAName, float distA,
                             const char *beaconBName, float distB,
                             const char *beaconCName, float distC,
                             float heading,
                             const char *currentBeaconName,
                             float turnAngle,
                             float forwardDistance,
                             const char *markGuide,
                             const char *markStatus)
{
    (void)markStatus;
    OLED_Clear();
    char buf[64];
    char distanceStr[16];
    char forwardStr[16];
    char shortA[8];
    char shortB[8];
    char shortC[8];
    char shortTarget[8];

    GetShortBeaconName(beaconAName, shortA, sizeof(shortA));
    GetShortBeaconName(beaconBName, shortB, sizeof(shortB));
    GetShortBeaconName(beaconCName, shortC, sizeof(shortC));
    GetShortBeaconName(currentBeaconName, shortTarget, sizeof(shortTarget));

    OLED_ShowString(0, 0, "                     ", FONT_SIZE_6x8);
    FormatDistanceForDisplay(distanceStr, distA);
    sprintf(buf, "%s:%sm(R:%d)", shortA, distanceStr, abs(g_beacons[0].currentRssi));
    OLED_ShowString(0, 0, buf, FONT_SIZE_6x8);

    OLED_ShowString(0, 8, "                     ", FONT_SIZE_6x8);
    FormatDistanceForDisplay(distanceStr, distB);
    sprintf(buf, "%s:%sm(R:%d)", shortB, distanceStr, abs(g_beacons[1].currentRssi));
    OLED_ShowString(0, 8, buf, FONT_SIZE_6x8);

    OLED_ShowString(0, 16, "                     ", FONT_SIZE_6x8);
    FormatDistanceForDisplay(distanceStr, distC);
    sprintf(buf, "%s:%sm(R:%d)", shortC, distanceStr, abs(g_beacons[2].currentRssi));
    OLED_ShowString(0, 16, buf, FONT_SIZE_6x8);

    OLED_ShowString(0, 24, "                     ", FONT_SIZE_6x8);
    // 显示GYRO_REL带方向（正=右转R，负=左转L）
    int headingInt = RoundFloatToInt(heading);
    const char* dirStr = (headingInt >= 0) ? "R" : "L";
    sprintf(buf, "G:%d%s", abs(headingInt), dirStr);
    OLED_ShowString(0, 24, buf, FONT_SIZE_6x8);

    OLED_ShowString(0, 32, "                     ", FONT_SIZE_6x8);
    sprintf(buf, "T:%s", shortTarget);
    OLED_ShowString(0, 32, buf, FONT_SIZE_6x8);

    if (turnAngle > -5.0f && turnAngle < 5.0f) {
        FormatFloat1(forwardStr, forwardDistance);
        sprintf(buf, "Go %sm", forwardStr);
    } else {
        int turnValue = RoundFloatToInt(turnAngle > 0 ? turnAngle : -turnAngle);
        FormatFloat1(forwardStr, forwardDistance);
        if (turnAngle > 0) {
            sprintf(buf, "R %d deg, %sm", turnValue, forwardStr);
        } else {
            sprintf(buf, "L %d deg, %sm", turnValue, forwardStr);
        }
    }
    OLED_ShowString(0, 40, buf, FONT_SIZE_6x8);

    OLED_ShowString(0, 48, markGuide, FONT_SIZE_6x8);
    OLED_ShowString(0, 56, markStatus, FONT_SIZE_6x8);
    OLED_Refresh();


}

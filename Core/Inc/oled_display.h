#ifndef __OLED_DISPLAY_H
#define __OLED_DISPLAY_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32f4xx_hal.h"

// OLED I2C地址，SH1106 SA0 = GND 时为 0x78（0x3C<<1），SA0 = VDD 时为 0x7A（0x3D<<1）
#define OLED_ADDR           0x78  // 0x3C << 1

// OLED分辨率
#define OLED_WIDTH          128
#define OLED_HEIGHT         64

// 命令/数据
#define OLED_CMD            0x00
#define OLED_DATA           0x40

// 字体大小
#define FONT_SIZE_6x8       0
#define FONT_SIZE_8x16      1

// 显示缓冲区
extern uint8_t OLED_GRAM[8][128];

// 初始化
uint8_t OLED_Init(I2C_HandleTypeDef *hi2c);
void OLED_Clear(void);
void OLED_Refresh(void);

// 基本绘图
void OLED_DrawPoint(uint8_t x, uint8_t y, uint8_t t);
void OLED_DrawLine(uint8_t x1, uint8_t y1, uint8_t x2, uint8_t y2);
void OLED_DrawRectangle(uint8_t x1, uint8_t y1, uint8_t x2, uint8_t y2);
void OLED_DrawCircle(uint8_t x, uint8_t y, uint8_t r);

// 字符和字符串
void OLED_ShowChar(uint8_t x, uint8_t y, uint8_t chr, uint8_t size);
void OLED_ShowString(uint8_t x, uint8_t y, const char *str, uint8_t size);
void OLED_ShowNumber(uint8_t x, uint8_t y, int32_t num, uint8_t len, uint8_t size);
void OLED_ShowFloat(uint8_t x, uint8_t y, float num, uint8_t size);

// 显示界面
void OLED_ShowStatus(const char *status);
void OLED_ShowDistance(uint8_t beaconIndex, float distance);
void OLED_ShowAngle(float relativeAngle, float targetAngle);
void OLED_ShowBeaconInfo(uint8_t beaconIndex, float distance, float angle);
void OLED_ShowNavigationInfo(float distance, float turnAngle);
void OLED_ShowNavigationPanel(const char *beaconAName, float distA,
                             const char *beaconBName, float distB,
                             const char *beaconCName, float distC,
                             float heading,
                             const char *currentBeaconName,
                             float turnAngle,
                             float forwardDistance,
                             const char *markGuide,
                             const char *markStatus);

#ifdef __cplusplus
}
#endif

#endif /* __OLED_DISPLAY_H */
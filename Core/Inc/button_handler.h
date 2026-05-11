#ifndef __BUTTON_HANDLER_H
#define __BUTTON_HANDLER_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32f4xx_hal.h"

// 按键引脚配置
#define BTN_POINT_PORT          GPIOA
#define BTN_POINT_PIN           GPIO_PIN_0

#define BTN_NAV_PORT            GPIOA
#define BTN_NAV_PIN             GPIO_PIN_1

#define BTN_BEACON_PORT         GPIOA
#define BTN_BEACON_PIN          GPIO_PIN_6

#define BTN_PAGE_PORT           GPIOA
#define BTN_PAGE_PIN            GPIO_PIN_8  // 翻页按钮使用 PA8

#define BTN_RESET_PORT          GPIOA
#define BTN_RESET_PIN           GPIO_PIN_7

#define BTN_STEP_INC_PORT       GPIOA
#define BTN_STEP_INC_PIN        GPIO_PIN_4

#define BTN_STEP_DEC_PORT       GPIOA
#define BTN_STEP_DEC_PIN        GPIO_PIN_5

// PA0 为高电平按下，其他按键低电平按下

// 按键退抖与长按
#define BTN_DEBOUNCE_MS         20
#define BTN_LONG_PRESS_MS       1000

// 步长配置
#define STEP_DISTANCE_DEFAULT   2.0f
#define STEP_DISTANCE_MIN       1.0f
#define STEP_DISTANCE_MAX       5.0f
#define STEP_DISTANCE_STEP      1.0f

void Button_Init(void);
void Button_Process(void);

uint8_t Button_IsPressed(uint16_t GPIO_Pin, GPIO_TypeDef *GPIO_Port);
uint8_t Button_IsLongPressed(uint16_t GPIO_Pin, GPIO_TypeDef *GPIO_Port);

void Button_HandlePoint(void);
void Button_HandleNav(void);
void Button_HandleBeacon(void);
void Button_HandleReset(void);
void Button_HandleStepInc(void);
void Button_HandleStepDec(void);

// 获取当前步长
float Button_GetStepDistance(void);
void Button_SetStepDistance(float distance);

// 信标坐标页面切换状态查询
uint8_t Button_IsBeaconPosPageActive(void);

#ifdef __cplusplus
}
#endif

#endif /* __BUTTON_HANDLER_H */
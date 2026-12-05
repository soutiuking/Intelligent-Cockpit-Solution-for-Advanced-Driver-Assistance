/*
 * SSD1306 128x32 软件 I2C 接口。
 * 模拟端与主方向盘端使用相同的引脚和函数接口：SCL=GPIO20，SDA=GPIO21；
 * OLED 模块使用自身的硬件复位，不连接独立 RES 引脚。
 */
#ifndef OLED_H
#define OLED_H

#include <stdint.h>

#include "driver/gpio.h"

#define OLED_SCL_PIN 20
#define OLED_SDA_PIN 21

#define OLED_CMD  0
#define OLED_DATA 1

extern uint8_t OLED_GRAM[128][4];

void OLED_Init(void);
void OLED_Clear(void);
void OLED_Refresh(void);
void OLED_RefreshPages(uint8_t start, uint8_t end);
void OLED_DrawPoint(uint8_t x, uint8_t y, uint8_t t);
void OLED_ShowChar(uint8_t x, uint8_t y, uint8_t chr, uint8_t size1, uint8_t mode);
void OLED_ShowString(uint8_t x, uint8_t y, const char *chr, uint8_t size1, uint8_t mode);
void OLED_ShowNum(uint8_t x, uint8_t y, uint32_t num, uint8_t len, uint8_t size1, uint8_t mode);
void OLED_ShowFloat(uint8_t x, uint8_t y, float num, uint8_t len, uint8_t size1, uint8_t mode);
void OLED_ColorTurn(uint8_t i);
void OLED_DisplayTurn(uint8_t i);
void OLED_WR_Byte(uint8_t dat, uint8_t mode);

void OLED_SDA_Set(void);
void OLED_SDA_Clr(void);
void OLED_SCL_Set(void);
void OLED_SCL_Clr(void);

#endif

//驱动层:OLED显示,I2C1,128x64,显存缓冲
#ifndef __OLED_H
#define __OLED_H

#include "main.h"
#include "i2c.h"

/* ---------------- 宏定义 ---------------- */
#define OLED_ADDRESS		0x78
#define SCREEN_PAGE_NUM		8
#define SCREEN_COLUMN		128
#define SCREEN_ROW		64

/* ---------------- 外部变量 ---------------- */
extern uint8_t ScreenBuffer[SCREEN_PAGE_NUM][SCREEN_COLUMN];	//显存,8页x128列

/* ---------------- 函数 ---------------- */
void OLED_Init(void);
void OLED_RefreshRAM(void);									//整屏刷新
void OLED_RefreshPage(uint8_t page);						//刷新一页(0~7)
void OLED_ClearRAM(void);									//清显存
void OLED_ShowStr(int16_t x,int16_t y,uint8_t ch[],uint8_t TextSize);	//ASCII,1=6x8,2=8x16
void OLED_ShowChinese(int16_t x,int16_t y,uint8_t *ch);		//GBK中文/ASCII混排

#endif

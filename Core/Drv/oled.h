//OLED显示驱动:硬件I2C1,显存缓冲架构,0.96寸128x64
#ifndef __OLED_H
#define __OLED_H

#include "main.h"
#include "i2c.h"

#define OLED_ADDRESS		0x78
#define SCREEN_PAGE_NUM		8
#define SCREEN_COLUMN		128
#define SCREEN_ROW		64

//显存缓冲,8页x128列
extern uint8_t ScreenBuffer[SCREEN_PAGE_NUM][SCREEN_COLUMN];

//底层写命令/写数据
void WriteCmd(uint8_t cmd);
void WriteDat(uint8_t dat);
void OLED_Init(void);
//显存操作
void OLED_RefreshRAM(void);
void OLED_RefreshPage(uint8_t page);	//只刷一页(page0~7),局部刷新用
void OLED_ClearRAM(void);
void OLED_SetPixel(int16_t x,int16_t y,uint8_t set_pixel);
//显示功能
void OLED_ShowStr(int16_t x,int16_t y,uint8_t ch[],uint8_t TextSize);
void OLED_ShowChinese(int16_t x,int16_t y,uint8_t *ch);


#endif

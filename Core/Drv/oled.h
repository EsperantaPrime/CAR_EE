//OLED显示驱动:硬件I2C1,显存缓冲架构,0.96寸128x64
#ifndef __OLED_H
#define __OLED_H

#include "main.h"
#include "i2c.h"

#define OLED_ADDRESS		0x78
#define SCREEN_PAGE_NUM		8
#define SCREEN_COLUMN		128
#define SCREEN_ROW		64

//滚动方向
#define LEFT	0x27
#define RIGHT	0x26
#define UP		0x29
#define DOWM	0x2A
//反色模式
#define ON		0xA7
#define OFF		0xA6

//显存缓冲,8页x128列
extern uint8_t ScreenBuffer[SCREEN_PAGE_NUM][SCREEN_COLUMN];

//底层写命令/写数据
void WriteCmd(uint8_t cmd);
void WriteDat(uint8_t dat);
//开关与初始化
void OLED_ON(void);
void OLED_OFF(void);
void OLED_CLS(void);
void OLED_Init(void);
//显存操作
void OLED_RefreshRAM(void);
void OLED_ClearRAM(void);
void OLED_SetPixel(int16_t x,int16_t y,uint8_t set_pixel);
//显示功能
void OLED_ShowStr(int16_t x,int16_t y,uint8_t ch[],uint8_t TextSize);
void OLED_ShowChinese(int16_t x,int16_t y,uint8_t *ch);
void OLED_ShowBMP(int16_t x0,int16_t y0,int16_t L,int16_t H,const uint8_t BMP[]);
//附加控制
void OLED_DisplayMode(uint8_t mode);
void OLED_IntensityControl(uint8_t intensity);
void OLED_Shift(uint8_t shift_num);
void OLED_HorizontalShift(uint8_t start_page,uint8_t end_page,uint8_t direction);

//兼容旧接口:页坐标直接显示,内部自动刷显存
void OLED_ShowChar(uint8_t x,uint8_t y,uint8_t chr,uint8_t sizey);
uint32_t oled_pow(uint8_t m,uint8_t n);
void OLED_ShowNum(uint8_t x,uint8_t y,uint32_t num,uint8_t len,uint8_t sizey);
void OLED_ShowString(uint8_t x,uint8_t y,uint8_t *chr,uint8_t sizey);

#endif

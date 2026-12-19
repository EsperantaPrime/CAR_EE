//控制层:路段模式管理,根据过线边沿切换直线/弧段
#ifndef _MODE_H
#define _MODE_H

#include <stdint.h>

extern uint16_t flag_times;		//过线次数,控制层判断奇偶段用

typedef enum 
{
	MODE_STRAIGHT,		//直线段,角度环定向
	MODE_CURVE,		//弧线段,循迹环定向
} Mode_t;

void Mode_Init(void);
void Mode_Sync(uint8_t present);	//发车同步基准;起点压线时离开的首个边沿也忽略
void Mode_Update(uint8_t present);	//送入当前是否压线,内部做边沿检测
Mode_t Mode_Get(void);
uint16_t Mode_GetFlag(void);		//调试用:当前过线计数

#endif

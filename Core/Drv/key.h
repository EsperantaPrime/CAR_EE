//硬件层:按键输入,PB11与PC13,边沿触发
#ifndef __KEY_H
#define __KEY_H

#include "main.h"

//按键编号,对应返回值位
#define KEY_PB11		0x01	//上/选择
#define KEY_PC13		0x02	//进入/返回

#define KEY_TIMES		2		//按键消抖采样次数

void Key_Init(void);
uint8_t Key_Scan(void);

#endif

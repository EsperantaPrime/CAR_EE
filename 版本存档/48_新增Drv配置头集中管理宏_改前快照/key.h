//驱动层:按键输入,PB11与PC13
#ifndef __KEY_H
#define __KEY_H

#include "main.h"

/* ---------------- 宏定义 ---------------- */
#define KEY_PB11				0x01			//下移/选择
#define KEY_PC13				0x02			//确认/返回
#define KEY_DEBOUNCE_COUNT		2				//消抖采样次数

/* ---------------- 函数 ---------------- */
void Key_Init(void);
uint8_t Key_Scan(void);							//返回新按下键的位掩码

#endif

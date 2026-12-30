//驱动层:按键输入,PB11与PC13
#ifndef __KEY_H
#define __KEY_H

#include "main.h"
#include "config.h"

/* ---------------- 函数 ---------------- */
void Key_Init(void);
uint8_t Key_Scan(void);							//返回新按下键的位掩码

#endif

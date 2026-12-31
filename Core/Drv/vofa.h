//驱动层:VOFA+收发,实验室uart_vofa移植,宏定义集中在config.h
#ifndef __VOFA_H
#define __VOFA_H

#include "main.h"
#include "config.h"

/* ---------------- 函数 ---------------- */
void vofa_draw_graphical(uint8_t _dataflag);		//按波形组打印数据
void vofa_printf(const char *format, ...);			//轻量打印,仅支持%.2f
void vofa_set_data(uint8_t _rx_byte);				//逐字节喂入接收解析

#endif

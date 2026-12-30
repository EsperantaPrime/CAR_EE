//驱动层:USART1行协议接收队列,中断收字节,主循环取整行
#ifndef __SERIAL_H
#define __SERIAL_H

#include "main.h"
#include "config.h"

/* ---------------- 函数 ---------------- */
void Serial_Init(void);
void Serial_SendString(char *text);
uint8_t Serial_GetPacket(char *line_buffer);	//取一行,有则返1
void Serial_OnRxByte(void);						//接收完成回调入口
void Serial_OnError(void);						//接收错误回调入口

#endif

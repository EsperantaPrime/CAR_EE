//驱动层:USART1行协议接收队列,中断收字节,主循环取整行
#ifndef __SERIAL_H
#define __SERIAL_H

#include "main.h"

#define SERIAL_LINE_LENGTH	4		//最多缓存4行
#define SERIAL_ROW_LENGTH	100		//每行最多99字符

#define SERIAL_RX_OK		0		//正常收
#define SERIAL_RX_DROP		1		//丢弃本行

extern char Serial_RxPacket[SERIAL_LINE_LENGTH][SERIAL_ROW_LENGTH];
extern volatile uint8_t Serial_RxCount;

void Serial_Init(void);
void Serial_SendByte(uint8_t Byte);
void Serial_SendArray(uint8_t *Array,uint16_t Length);
void Serial_SendString(char *String);
void Serial_SendNumber(uint32_t Number,uint8_t Length);
void Serial_Printf(char *format,...);
uint8_t Serial_GetPacket(char *buf);
void Serial_OnRxByte(void);
void Serial_OnError(void);


#endif

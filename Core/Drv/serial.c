//驱动层:USART1行协议接收队列,中断收字节,主循环取整行
#include "main.h"
#include "usart.h"
#include "serial.h"
#include <stdio.h>
#include <stdarg.h>

char Serial_RxPacket[SERIAL_LINE_LENGTH][SERIAL_ROW_LENGTH];
volatile uint8_t Serial_RxCount = 0;

static uint8_t s_rx_byte;			//HAL单字节接收缓冲
static uint8_t s_rx_state;			//0=正常收,1=丢弃本行
static uint8_t s_rx_line;			//行写指针
static uint8_t s_rx_row;			//列写指针

//重装单字节接收,HAL每次收完会关中断,必须重新挂载
static void Serial_StartRx(void)
{
	HAL_UART_Receive_IT(&huart1,&s_rx_byte,1);
}

//收一个字节,只在串口中断里调用
static void Serial_RxByte(uint8_t d)
{
	if(d=='\r') return;				//忽略回车,只用\n结束一行

	if(d=='\n')
	{
		if(s_rx_state==SERIAL_RX_OK && Serial_RxCount<SERIAL_LINE_LENGTH)
		{
			Serial_RxPacket[s_rx_line][s_rx_row]='\0';
			Serial_RxCount++;
			s_rx_line=(s_rx_line+1)%SERIAL_LINE_LENGTH;
		}
		s_rx_state=(Serial_RxCount<SERIAL_LINE_LENGTH)?SERIAL_RX_OK:SERIAL_RX_DROP;
		s_rx_row=0;
		return;
	}

	if(s_rx_state==SERIAL_RX_DROP || Serial_RxCount>=SERIAL_LINE_LENGTH)
	{
		s_rx_state=SERIAL_RX_DROP;	//队列满或超长,本行剩下全丢
		return;
	}

	if(s_rx_row<SERIAL_ROW_LENGTH-1)
	{
		Serial_RxPacket[s_rx_line][s_rx_row++]=(char)d;
	}
	else
	{
		s_rx_state=SERIAL_RX_DROP;	//超过99字符,丢到\n重新同步
		s_rx_row=0;
	}
}

//初始化:USART1的NVIC和单字节中断接收
void Serial_Init(void)
{
	HAL_NVIC_SetPriority(USART1_IRQn,1,1);
	HAL_NVIC_EnableIRQ(USART1_IRQn);
	Serial_StartRx();
}

void Serial_SendByte(uint8_t Byte)
{
	HAL_UART_Transmit(&huart1,&Byte,1,0xFFFF);
}

void Serial_SendArray(uint8_t *Array,uint16_t Length)
{
	uint16_t i;
	for(i=0;i<Length;i++) Serial_SendByte(Array[i]);
}

void Serial_SendString(char *String)
{
	uint16_t i;
	for(i=0;String[i]!='\0';i++) Serial_SendByte((uint8_t)String[i]);
}

static uint32_t Serial_Pow(uint32_t X,uint32_t Y)
{
	uint32_t Result=1;
	while(Y--) Result*=X;
	return Result;
}

void Serial_SendNumber(uint32_t Number,uint8_t Length)
{
	uint8_t i;
	for(i=0;i<Length;i++)
		Serial_SendByte((uint8_t)(Number/Serial_Pow(10,Length-i-1)%10+'0'));
}

//不用printf重定向时的格式化发送,用snprintf防溢出
void Serial_Printf(char *format,...)
{
	char String[100];
	va_list arg;
	va_start(arg,format);
	vsnprintf(String,sizeof(String),format,arg);
	va_end(arg);
	Serial_SendString(String);
}

//主循环取一行,有则返1并写入buf,buf至少SERIAL_ROW_LENGTH字节
uint8_t Serial_GetPacket(char *buf)
{
	static uint8_t rx_read;
	uint8_t i=0;

	if(Serial_RxCount==0) return 0;

	__disable_irq();				//取数时关中断,防止队列计数被同时改
	while(Serial_RxPacket[rx_read][i]!='\0' && i<SERIAL_ROW_LENGTH-1)
	{
		buf[i]=Serial_RxPacket[rx_read][i];
		i++;
	}
	buf[i]='\0';
	rx_read=(rx_read+1)%SERIAL_LINE_LENGTH;
	Serial_RxCount--;
	__enable_irq();
	return 1;
}

//USART1来了一个字节,由usart.c的回调转发进来
void Serial_OnRxByte(void)
{
	Serial_RxByte(s_rx_byte);
	Serial_StartRx();
}

//USART1接收出错,丢掉当前行重新同步
void Serial_OnError(void)
{
	s_rx_state = SERIAL_RX_DROP;
	s_rx_row = 0;
	//BUSY时传输还在,完成回调会重装;READY时才在这里补装
	if(huart1.RxState==HAL_UART_STATE_READY) Serial_StartRx();
}

//驱动层:USART1行协议接收队列
#include "main.h"
#include "usart.h"
#include "serial.h"

static char Serial_RxPacket[SERIAL_LINE_LENGTH][SERIAL_ROW_LENGTH];	//接收队列
static volatile uint8_t Serial_RxCount = 0;						//已完成行数

static uint8_t s_rx_byte;	//单字节接收缓冲
static uint8_t s_rx_state;	//0=正常接收,1=丢弃本行
static uint8_t s_rx_line;	//写行指针
static uint8_t s_rx_row;	//写列指针

//重装单字节中断接收
static void Serial_StartRx(void)
{
	HAL_UART_Receive_IT(&huart1,&s_rx_byte,1);
}

//收一个字节,行尾\n结束,超长丢弃
static void Serial_RxByte(uint8_t d)
{
	if(d=='\r') return;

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
		s_rx_state=SERIAL_RX_DROP;
		return;
	}

	if(s_rx_row<SERIAL_ROW_LENGTH-1)
	{
		Serial_RxPacket[s_rx_line][s_rx_row++]=(char)d;
	}
	else
	{
		s_rx_state=SERIAL_RX_DROP;
		s_rx_row=0;
	}
}

//初始化USART1中断接收
void Serial_Init(void)
{
	HAL_NVIC_SetPriority(USART1_IRQn,1,1);
	HAL_NVIC_EnableIRQ(USART1_IRQn);
	Serial_StartRx();
}

//发1字节
static void Serial_SendByte(uint8_t Byte)
{
	HAL_UART_Transmit(&huart1,&Byte,1,0xFFFF);
}

//发字符串
void Serial_SendString(char *String)
{
	uint16_t i;
	for(i=0;String[i]!='\0';i++) Serial_SendByte((uint8_t)String[i]);
}

//取一行到buf,buf至少SERIAL_ROW_LENGTH字节
uint8_t Serial_GetPacket(char *buf)
{
	static uint8_t rx_read;
	uint8_t i=0;

	if(Serial_RxCount==0) return 0;

	__disable_irq();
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

//接收完成:收字节并重装中断
void Serial_OnRxByte(void)
{
	Serial_RxByte(s_rx_byte);
	Serial_StartRx();
}

//接收错误:丢本行重新同步
void Serial_OnError(void)
{
	s_rx_state = SERIAL_RX_DROP;
	s_rx_row = 0;
	if(huart1.RxState==HAL_UART_STATE_READY) Serial_StartRx();
}

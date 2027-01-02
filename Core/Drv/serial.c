//驱动层:USART1行协议接收队列
#include "main.h"
#include "usart.h"
#include "serial.h"
#include "vofa.h"

static char serial_receive_lines[SERIAL_LINE_LENGTH][SERIAL_ROW_LENGTH];	//接收队列
static volatile uint8_t serial_receive_count = 0;							//已完成行数

static uint8_t serial_tx_buffer[SERIAL_TX_LENGTH];	//DMA发送缓冲

static uint8_t receive_byte;	//单字节接收缓冲
static uint8_t receive_state;	//0=正常接收,1=丢弃本行
static uint8_t receive_line_index;	//写行指针
static uint8_t receive_column_index;	//写列指针

//重装单字节中断接收
static void Serial_StartRx(void)
{
	HAL_UART_Receive_IT(&huart1,&receive_byte,1);
}

//收一个字节,行尾\n结束,超长丢弃
static void Serial_RxByte(uint8_t incoming_byte)
{
	if(incoming_byte=='\r') return;

	if(incoming_byte=='\n')
	{
		if(receive_state==SERIAL_RECEIVE_OK && serial_receive_count<SERIAL_LINE_LENGTH)
		{
			serial_receive_lines[receive_line_index][receive_column_index]='\0';
			serial_receive_count++;
			receive_line_index=(receive_line_index+1)%SERIAL_LINE_LENGTH;
		}
		receive_state=(serial_receive_count<SERIAL_LINE_LENGTH)?SERIAL_RECEIVE_OK:SERIAL_RECEIVE_DROP;
		receive_column_index=0;
		return;
	}

	if(receive_state==SERIAL_RECEIVE_DROP || serial_receive_count>=SERIAL_LINE_LENGTH)
	{
		receive_state=SERIAL_RECEIVE_DROP;
		return;
	}

	if(receive_column_index<SERIAL_ROW_LENGTH-1)
	{
		serial_receive_lines[receive_line_index][receive_column_index++]=(char)incoming_byte;
	}
	else
	{
		receive_state=SERIAL_RECEIVE_DROP;
		receive_column_index=0;
	}
}

//初始化USART1中断接收
void Serial_Init(void)
{
	HAL_NVIC_SetPriority(USART1_IRQn,1,1);
	HAL_NVIC_EnableIRQ(USART1_IRQn);
	Serial_StartRx();
}

//发字符串:DMA发送,等上一帧结束后再装新帧
void Serial_SendString(char *text)
{
	uint16_t index,length=0;
	uint32_t timeout=0;

	while(text[length]!='\0' && length<SERIAL_TX_LENGTH-1) length++;
	if(length==0) return;

	for(index=0;index<length;index++) serial_tx_buffer[index]=(uint8_t)text[index];

	while(huart1.gState!=HAL_UART_STATE_READY && timeout<SERIAL_TX_TIMEOUT) timeout++;
	if(huart1.gState!=HAL_UART_STATE_READY) HAL_UART_AbortTransmit(&huart1);
	HAL_UART_Transmit_DMA(&huart1,serial_tx_buffer,length);
}

//取一行到line_buffer,line_buffer至少SERIAL_ROW_LENGTH字节
uint8_t Serial_GetPacket(char *line_buffer)
{
	static uint8_t read_line_index;
	uint8_t index=0;

	if(serial_receive_count==0) return 0;

	__disable_irq();
	while(serial_receive_lines[read_line_index][index]!='\0' && index<SERIAL_ROW_LENGTH-1)
	{
		line_buffer[index]=serial_receive_lines[read_line_index][index];
		index++;
	}
	line_buffer[index]='\0';
	read_line_index=(read_line_index+1)%SERIAL_LINE_LENGTH;
	serial_receive_count--;
	__enable_irq();
	return 1;
}

//接收完成:收字节并重装中断
void Serial_OnRxByte(void)
{
	Serial_RxByte(receive_byte);
	vofa_set_data(receive_byte);		//VOFA+命令解析
	Serial_StartRx();
}

//接收错误:丢本行重新同步
void Serial_OnError(void)
{
	receive_state = SERIAL_RECEIVE_DROP;
	receive_column_index = 0;
	if(huart1.RxState==HAL_UART_STATE_READY) Serial_StartRx();
}

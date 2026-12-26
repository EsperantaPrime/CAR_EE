//硬件层:单轴航向模块(USART2 PA2/PA3 115200bps),只解析5字节Yaw帧
#include "imu.h"
#include "usart.h"

static float s_yaw = 0.0f;	//航向角,单位度 -180~180

//串口2初始化:USART2硬件配置由CubeMX的MX_USART2_UART_Init完成(115200),这里配NVIC并开接收中断
void uart2_init(uint32_t bound)
{
	(void)bound;	//波特率由MX_USART2_UART_Init设置
	HAL_NVIC_SetPriority(USART2_IRQn,2,2);
	HAL_NVIC_EnableIRQ(USART2_IRQn);
	__HAL_UART_ENABLE_IT(&huart2,UART_IT_RXNE);
}

//单轴模块5字节短帧:0x5A + TYPE + DATA_L + DATA_H + SUM(前4字节和低8位)
//TYPE:0xAA=Z轴角速度(未使用) 0xBB=航向角Yaw(/32768*180°)
static void CopeSerial2Data(unsigned char ucData)
{
	static unsigned char ucRxBuffer[5];
	static unsigned char ucRxCnt = 0;
	unsigned char sum;

	if (ucRxCnt == 0 && ucData != 0x5A) return;	//未收帧且非帧头,直接丢
	ucRxBuffer[ucRxCnt++] = ucData;
	if (ucRxCnt < 5) return;	//等满5字节

	ucRxCnt = 0;
	sum = (unsigned char)(ucRxBuffer[0] + ucRxBuffer[1] + ucRxBuffer[2] + ucRxBuffer[3]);
	if (sum != ucRxBuffer[4]) return;	//校验失败丢弃

	if (ucRxBuffer[1] == 0xBB)	//角度帧:航向角Yaw
	{
		short yaw = (short)((ucRxBuffer[3] << 8) | ucRxBuffer[2]);
		s_yaw = (float)yaw / 32768.0f * 180.0f;
	}
}

//返回当前Yaw角(Z轴角度),单位°,范围-180~180
float Yaw(void)
{
	return s_yaw;
}

//串口2中断服务函数
void USART2_IRQHandler(void)
{
	if (__HAL_UART_GET_FLAG(&huart2, UART_FLAG_RXNE) != RESET)
	{
		CopeSerial2Data((unsigned char)(huart2.Instance->DR & 0xFFU));
	}
	if (__HAL_UART_GET_FLAG(&huart2, UART_FLAG_ORE) != RESET)
	{
		__HAL_UART_CLEAR_OREFLAG(&huart2);
	}
}

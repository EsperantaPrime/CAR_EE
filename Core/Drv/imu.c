//驱动层:单轴航向模块,USART2(PA2/PA3,115200),只解析Yaw帧
#include "imu.h"
#include "usart.h"

#define YAW_GAIN_POS	1.01408f	//正向标度补偿 360/355
#define YAW_GAIN_NEG	1.00200f	//负向标度补偿(360/358下调,修BD段多圈后往圆内偏)
#define YAW_NOISE_DEG	0.1f		//小于该增量视为噪声,不补偿

static float s_yaw = 0.0f;	//补偿后航向角,度,-180~180
static float s_raw = 0.0f;	//上帧原始Yaw,度
static uint8_t s_raw_valid = 0;	//1=已收首帧

//串口2中断配置
void uart2_init(uint32_t bound)
{
	(void)bound;
	HAL_NVIC_SetPriority(USART2_IRQn,2,2);
	HAL_NVIC_EnableIRQ(USART2_IRQn);
	__HAL_UART_ENABLE_IT(&huart2,UART_IT_RXNE);
}

//5字节帧:0x5A + TYPE + DATA_L + DATA_H + SUM
//TYPE 0xAA=角速度(未用),0xBB=Yaw
static void CopeSerial2Data(unsigned char ucData)
{
	static unsigned char ucRxBuffer[5];
	static unsigned char ucRxCnt = 0;
	unsigned char sum;

	if (ucRxCnt == 0 && ucData != 0x5A) return;
	ucRxBuffer[ucRxCnt++] = ucData;
	if (ucRxCnt < 5) return;

	ucRxCnt = 0;
	sum = (unsigned char)(ucRxBuffer[0] + ucRxBuffer[1] + ucRxBuffer[2] + ucRxBuffer[3]);
	if (sum != ucRxBuffer[4]) return;

	if (ucRxBuffer[1] == 0xBB)
	{
		short yaw = (short)((ucRxBuffer[3] << 8) | ucRxBuffer[2]);
		float raw = (float)yaw / 32768.0f * 180.0f;
		float d;

		if (s_raw_valid == 0)
		{
			s_raw = raw;
			s_yaw = raw;
			s_raw_valid = 1;
			return;
		}
		d = raw - s_raw;
		s_raw = raw;
		if (d > 180.0f) d -= 360.0f;
		if (d < -180.0f) d += 360.0f;
		//按转向做标度补偿,小增量原样累加
		if (d > YAW_NOISE_DEG) s_yaw += d * YAW_GAIN_POS;
		else if (d < -YAW_NOISE_DEG) s_yaw += d * YAW_GAIN_NEG;
		else s_yaw += d;
		if (s_yaw > 180.0f) s_yaw -= 360.0f;
		if (s_yaw < -180.0f) s_yaw += 360.0f;
	}
}

//读当前Yaw,单位度
float Yaw(void)
{
	return s_yaw;
}

//串口2中断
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

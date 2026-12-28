//驱动层:单轴航向模块,USART2(PA2/PA3,115200),只解析Yaw帧
#include "imu.h"
#include "usart.h"

#define YAW_GAIN_POSITIVE	1.01408f		//正向标度补偿 360/355
#define YAW_GAIN_NEGATIVE	1.00300f		//负向标度补偿(360/358下调,修BD段多圈后往圆内偏)
#define YAW_NOISE_DEGREES	0.1f			//小于该增量视为噪声,不补偿

static float compensated_yaw = 0.0f;		//补偿后航向角,度,-180~180
static float previous_raw_yaw = 0.0f;		//上帧原始Yaw,度
static uint8_t first_frame_received = 0;	//1=已收首帧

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
static void Imu_ParseByte(unsigned char received_byte)
{
	static unsigned char receive_buffer[5];
	static unsigned char receive_count = 0;
	unsigned char checksum;

	if (receive_count == 0 && received_byte != 0x5A) return;
	receive_buffer[receive_count++] = received_byte;
	if (receive_count < 5) return;

	receive_count = 0;
	checksum = (unsigned char)(receive_buffer[0] + receive_buffer[1] + receive_buffer[2] + receive_buffer[3]);
	if (checksum != receive_buffer[4]) return;

	if (receive_buffer[1] == 0xBB)
	{
		short raw_yaw_integer = (short)((receive_buffer[3] << 8) | receive_buffer[2]);
		float raw_yaw = (float)raw_yaw_integer / 32768.0f * 180.0f;
		float yaw_delta;

		if (first_frame_received == 0)
		{
			previous_raw_yaw = raw_yaw;
			compensated_yaw = raw_yaw;
			first_frame_received = 1;
			return;
		}
		yaw_delta = raw_yaw - previous_raw_yaw;
		previous_raw_yaw = raw_yaw;
		if (yaw_delta > 180.0f) yaw_delta -= 360.0f;
		if (yaw_delta < -180.0f) yaw_delta += 360.0f;
		//按转向做标度补偿,小增量原样累加
		if (yaw_delta > YAW_NOISE_DEGREES) compensated_yaw += yaw_delta * YAW_GAIN_POSITIVE;
		else if (yaw_delta < -YAW_NOISE_DEGREES) compensated_yaw += yaw_delta * YAW_GAIN_NEGATIVE;
		else compensated_yaw += yaw_delta;
		if (compensated_yaw > 180.0f) compensated_yaw -= 360.0f;
		if (compensated_yaw < -180.0f) compensated_yaw += 360.0f;
	}
}

//读当前Yaw,单位度
float Yaw(void)
{
	return compensated_yaw;
}

//串口2中断
void USART2_IRQHandler(void)
{
	if (__HAL_UART_GET_FLAG(&huart2, UART_FLAG_RXNE) != RESET)
	{
		Imu_ParseByte((unsigned char)(huart2.Instance->DR & 0xFFU));
	}
	if (__HAL_UART_GET_FLAG(&huart2, UART_FLAG_ORE) != RESET)
	{
		__HAL_UART_CLEAR_OREFLAG(&huart2);
	}
}

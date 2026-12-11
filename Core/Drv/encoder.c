//硬件层:编码器测速,定时器编码器模式计数,换算成转速与位移
#include "encoder.h"
#include "tim.h"

//启动两路编码器:TIM2接左轮PA0/PA1,TIM3接右轮PA6/PA7
void Encoder_Init(void)
{
	HAL_TIM_Encoder_Start(&htim2,TIM_CHANNEL_ALL);
	HAL_TIM_Encoder_Start(&htim3,TIM_CHANNEL_ALL);
}

//读取指定路累计脉冲数
//强转int16_t是为了把65535还原成-1,得到带符号的转向
int16_t Encoder_Read(Motor_Channel ch)
{
	if(ch == left)
	{
		return (int16_t)__HAL_TIM_GET_COUNTER(&htim2);
	}
	else
	{
		return (int16_t)__HAL_TIM_GET_COUNTER(&htim3);
	}
}

//读取并清零指定路脉冲数
//每个控制周期调用一次,返回值就是这一周期的增量
int16_t Encoder_ReadClear(Motor_Channel ch)
{
	int16_t cnt;

	if(ch == left)
	{
		cnt = (int16_t)__HAL_TIM_GET_COUNTER(&htim2);
		__HAL_TIM_SET_COUNTER(&htim2,0);
	}
	else
	{
		cnt = (int16_t)__HAL_TIM_GET_COUNTER(&htim3);
		__HAL_TIM_SET_COUNTER(&htim3,0);
	}
	return cnt;
}

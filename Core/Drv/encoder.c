//驱动层:编码器测速,左轮TIM2(PA0/PA1),右轮TIM3(PA6/PA7)
#include "encoder.h"
#include "tim.h"

//启动两路编码器
void Encoder_Init(void)
{
	HAL_TIM_Encoder_Start(&htim2,TIM_CHANNEL_ALL);
	HAL_TIM_Encoder_Start(&htim3,TIM_CHANNEL_ALL);
}

//读取并清零指定路脉冲数
int16_t Encoder_ReadClear(Motor_Channel channel)
{
	int16_t pulse_count;

	if(channel == left)
	{
		pulse_count = (int16_t)__HAL_TIM_GET_COUNTER(&htim2);
		__HAL_TIM_SET_COUNTER(&htim2,0);
	}
	else
	{
		pulse_count = (int16_t)__HAL_TIM_GET_COUNTER(&htim3);
		__HAL_TIM_SET_COUNTER(&htim3,0);
	}
	return (int16_t)(-pulse_count);		//取反,使前进与正PWM同号
}

//硬件层:编码器测速,定时器编码器模式计数,换算成转速与位移
#include "encoder.h"
#include "tim.h"

//启动两路编码器:左轮(物理左)编码器接在PA0/PA1(TIM2),右轮(物理右)接在PA6/PA7(TIM3)
//(与电机通道一起按实测物理左右重新对齐)
void Encoder_Init(void)
{
	HAL_TIM_Encoder_Start(&htim2,TIM_CHANNEL_ALL);
	HAL_TIM_Encoder_Start(&htim3,TIM_CHANNEL_ALL);
}


//读取并清零指定路脉冲数
//每个控制周期调用一次,返回值就是这一周期的增量
int16_t Encoder_ReadClear(Motor_Channel ch)
{
	int16_t cnt;

	if(ch == left)
	{
		cnt = (int16_t)__HAL_TIM_GET_COUNTER(&htim2);	//物理左轮接TIM2(PA0/PA1)
		__HAL_TIM_SET_COUNTER(&htim2,0);
	}
	else
	{
		cnt = (int16_t)__HAL_TIM_GET_COUNTER(&htim3);	//物理右轮接TIM3(PA6/PA7)
		__HAL_TIM_SET_COUNTER(&htim3,0);
	}
	return (int16_t)(-cnt);	//实测正PWM前进时计数为负,取反让实测与前进同号
}

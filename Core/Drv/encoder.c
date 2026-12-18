//硬件层:编码器测速,定时器编码器模式计数,换算成转速与位移
#include "encoder.h"
#include "tim.h"

//启动两路编码器:左轮编码器接在PA6/PA7(TIM3),右轮接在PA0/PA1(TIM2)
//(XH线束与板子标注相反,不好拆,在软件里对调)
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
		cnt = (int16_t)__HAL_TIM_GET_COUNTER(&htim3);	//左轮实际接TIM3(PA6/PA7)
		__HAL_TIM_SET_COUNTER(&htim3,0);
	}
	else
	{
		cnt = (int16_t)__HAL_TIM_GET_COUNTER(&htim2);	//右轮实际接TIM2(PA0/PA1)
		__HAL_TIM_SET_COUNTER(&htim2,0);
	}
	return (int16_t)(-cnt);	//实测正PWM前进时计数为负,取反让实测与前进同号
}

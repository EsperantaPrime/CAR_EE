//硬件层:电机驱动,方向脚电平与PWM占空比,对外只暴露带符号的设定值
#pragma once

#include "main.h"

//电机通道编号
typedef enum
{
	left = 0,   
	right = 1   
} Motor_Channel;

void Motor_SetPWM(int16_t pwma,int16_t pwmb);

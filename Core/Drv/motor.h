//驱动层:电机驱动,TB6612方向脚+PWM,定时器TIM4
#pragma once

#include "main.h"

/* ---------------- 类型 ---------------- */
typedef enum
{
	left = 0,	//左轮
	right = 1	//右轮
} Motor_Channel;

/* ---------------- 函数 ---------------- */
//设两路电机:正值正转,负值反转,0刹车
void Motor_SetPWM(int16_t left_pulse_width,int16_t right_pulse_width);

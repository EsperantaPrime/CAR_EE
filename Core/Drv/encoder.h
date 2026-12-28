//驱动层:编码器测速,定时器编码器模式计数
#pragma once
#include "main.h"
#include "motor.h"

//启动两路编码器
void Encoder_Init(void);

//读取并清零指定路脉冲数
int16_t Encoder_ReadClear(Motor_Channel channel);

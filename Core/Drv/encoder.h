//硬件层:编码器测速,定时器编码器模式计数,换算成转速与位移
#pragma once
#include "main.h"
#include "motor.h"

//启动两路编码器,需在主循环前调用
void Encoder_Init(void);

//读取指定路累计脉冲数,正反转对应正负号
int16_t Encoder_Read(Motor_Channel ch);

//读取并清零指定路脉冲数,用于周期性测速
int16_t Encoder_ReadClear(Motor_Channel ch);

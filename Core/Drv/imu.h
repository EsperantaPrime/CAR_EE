//驱动层:单轴航向模块,USART2 5字节短帧,输出Yaw
#ifndef __IMU_H
#define __IMU_H

#include "main.h"

void uart2_init(uint32_t bound);	//串口2中断配置
float Yaw(void);					//读航向角,度,-180~180

#endif

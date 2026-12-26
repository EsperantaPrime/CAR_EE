//硬件层:单轴航向模块,USART2 5字节短帧,只取航向角Yaw
#ifndef __IMU_H
#define __IMU_H

#include "main.h"

void uart2_init(uint32_t bound);
float Yaw(void);

#endif

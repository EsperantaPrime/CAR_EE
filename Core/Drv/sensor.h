//硬件层:12路红外循迹传感器,GPIO输入
#ifndef __SENSOR_H
#define __SENSOR_H

#include "main.h"

//通道数
#define SENSOR_COUNT      12
//压线有效电平:1=高电平压线,0=低电平压线
#define SENSOR_ACTIVE     1

//12路采样结果
typedef struct
{
	uint16_t mask;     //位图,bit0=第0路,bit11=第11路
	int16_t position;  //加权位置,-5500最左~+5500最右
	uint8_t count;     //压线路数
	uint8_t present;   //1=检测到黑线
} Sensor_Data;

void Sensor_Init(void);
void Sensor_Read(Sensor_Data *data);

#endif

//硬件层:11路红外循迹传感器(最左一路故障已剔除),GPIO输入
#ifndef __SENSOR_H
#define __SENSOR_H

#include "main.h"

//通道数
#define SENSOR_COUNT      11	//原12路,最左(ch0/编号14)故障不参与计算
//压线有效电平:1=高电平压线,0=低电平压线
#define SENSOR_ACTIVE     1

//11路采样结果
typedef struct
{
	uint16_t mask;     //位图,bit0=最左有效路..bit10=最右路
	int16_t position;  //加权位置,-4500最左有效路~+5500最右
	uint8_t count;     //压线路数
	uint8_t present;   //1=检测到黑线
} Sensor_Data;

void Sensor_Read(Sensor_Data *data);

#endif

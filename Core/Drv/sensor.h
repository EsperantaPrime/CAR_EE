//驱动层:12路红外循迹传感器,GPIO输入
#ifndef __SENSOR_H
#define __SENSOR_H

#include "main.h"

/* ---------------- 宏定义 ---------------- */
#define SENSOR_COUNT      12	//通道数
#define SENSOR_ACTIVE     1		//压线有效电平

/* ---------------- 类型 ---------------- */
typedef struct
{
	uint16_t mask;		//位图,bit0=最左..bit11=最右
	int16_t position;	//加权位置,-5500~+5500
	uint8_t count;		//压线路数
	uint8_t present;	//1=检测到黑线
} Sensor_Data;

/* ---------------- 函数 ---------------- */
void Sensor_Read(Sensor_Data *data);

#endif

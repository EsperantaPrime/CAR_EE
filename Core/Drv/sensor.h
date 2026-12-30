//驱动层:11路红外循迹传感器,GPIO输入
#ifndef __SENSOR_H
#define __SENSOR_H

#include "main.h"
#include "config.h"

/* ---------------- 类型 ---------------- */
typedef struct
{
	uint16_t channel_mask;		//位图,bit0=最左..bit10=最右
	int16_t weighted_position;	//加权位置,-10000~+10000,PA5为0
	uint8_t active_count;		//压线路数
	uint8_t line_present;		//1=检测到黑线
} Sensor_Data;

/* ---------------- 函数 ---------------- */
void Sensor_Read(Sensor_Data *data);

#endif

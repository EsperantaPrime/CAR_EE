//循迹控制:读灰度传感器,算偏差,输出左右轮差速修正
#include "line.h"

int16_t Line_GetCorrection(Sensor_Data *data)
{
	if(data->present == 0) return 0;    //丢线不修正,保持直行找线

	//position±5500除1000得偏离路数±5.5,再乘每路修正量
	return (int16_t)(LINE_KP * (float)data->position / 1000.0f);
}

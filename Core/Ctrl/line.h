//循迹控制:读灰度传感器,算偏差,输出左右轮差速修正
#ifndef __LINE_H
#define __LINE_H

#include "sensor.h"

//每偏离一路的差速修正量,单位:脉冲/10ms,实车标定
#define LINE_KP  3.0f

//算循迹修正:正值右转,负值左转,0不修正
int16_t Line_GetCorrection(Sensor_Data *data);

#endif

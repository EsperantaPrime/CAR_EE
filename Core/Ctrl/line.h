//控制层:循迹修正,增量式PID,误差取自灰度加权位置
#ifndef __LINE_H
#define __LINE_H

#include "sensor.h"
#include "config.h"

/* ---------------- 函数 ---------------- */
//算循迹修正:正值右转,负值左转,丢线保持上次修正
int16_t Line_GetCorrection(Sensor_Data *data);
//清PID历史与输出
void Line_Reset(void);

#endif

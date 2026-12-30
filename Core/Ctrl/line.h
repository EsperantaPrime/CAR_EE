//控制层:循迹修正,增量式PID,误差取自灰度加权位置
#ifndef __LINE_H
#define __LINE_H

#include "sensor.h"

/* ---------------- 宏定义 ---------------- */
#define LINE_PROPORTIONAL_GAIN       	20.0f	//比例
#define LINE_INTEGRAL_GAIN        		70.0f	//积分
#define LINE_DERIVATIVE_GAIN      	  	0.02f	//微分
#define LINE_PERIOD    					0.01f	//控制周期,单位s
#define LINE_CORRECTION_MAXIMUM  		80		//输出限幅±45脉冲

/* ---------------- 函数 ---------------- */
//算循迹修正:正值右转,负值左转,丢线保持上次修正
int16_t Line_GetCorrection(Sensor_Data *data);
//清PID历史与输出
void Line_Reset(void);

#endif

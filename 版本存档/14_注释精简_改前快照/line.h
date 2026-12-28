//控制层:循迹修正,增量式PID,误差取自灰度加权位置
#ifndef __LINE_H
#define __LINE_H

#include "sensor.h"

/* ---------------- 宏定义 ---------------- */
#define LINE_PROPORTIONAL_GAIN       	8.75f	//比例(原7,随速度+25%)
#define LINE_INTEGRAL_GAIN        		43.0f	//积分(原30,随速度+25%)
#define LINE_DERIVATIVE_GAIN      	  	0.0f	//微分
#define LINE_PERIOD    					0.01f	//控制周期,单位s
#define LINE_CORRECTION_MAXIMUM  		25		//输出限幅±25脉冲(原20,随速度+25%)

/* ---------------- 函数 ---------------- */
//算循迹修正:正值右转,负值左转,丢线保持上次修正
int16_t Line_GetCorrection(Sensor_Data *data);
//清PID历史与输出
void Line_Reset(void);

#endif

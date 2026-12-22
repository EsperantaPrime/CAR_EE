//循迹控制:读灰度传感器,算偏差,输出左右轮差速修正(增量式PID)
#ifndef __LINE_H
#define __LINE_H

#include "sensor.h"

//循迹增量式PID:误差e=position/1000(单位:路,约-4.5~+5.5)
#define LINE_KP        10.0f	//比例:误差变化1路 → 一次多修10脉冲(实车调定)
#define LINE_KI        70.0f	//积分:稳态偏差累积修正(乘周期dt),实车调定
#define LINE_KD        0.0f	//微分:数字灰度下保持0,避免放大量化跳变
#define LINE_PERIOD    0.01f	//控制周期10ms
#define LINE_CORR_MAX  60	//修正限幅±60:弯角满修正时内轮停转、外轮提速

//算循迹修正(增量式PID):正值右转,负值左转,丢线返回0
int16_t Line_GetCorrection(Sensor_Data *data);
//清PID历史与输出,停机/重新发车时调用
void Line_Reset(void);

#endif

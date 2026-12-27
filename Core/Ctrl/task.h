//控制层:任务状态机,决定待机/运行并输出速度与角度
#ifndef __TASK_H
#define __TASK_H

#include "main.h"

/* ---------------- 外部变量 ---------------- */
extern uint16_t flag_times;		//过线次数,全局只读
extern uint32_t arc_cal_pl,arc_cal_pr;		//最近弧段左右累计脉冲
extern uint16_t arc_cal_ticks;				//最近弧段拍数
extern int16_t arc_cal_yaw_s,arc_cal_yaw_e;	//最近弧段进/出角,度x10

/* ---------------- 类型 ---------------- */
typedef enum
{
	TASK_IDLE,		//待机
	TASK_RUN		//运行
} TaskState_t;

/* ---------------- 函数 ---------------- */
void Task_Init(void);
void Task_Task(void);			//10ms周期调度

#endif

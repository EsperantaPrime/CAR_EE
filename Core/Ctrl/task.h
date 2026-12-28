//控制层:任务状态机,决定待机/运行/完成并输出速度与角度
#ifndef __TASK_H
#define __TASK_H

#include "main.h"

/* ---------------- 外部变量 ---------------- */
extern uint16_t crossing_count;		//过线次数,全局只读

/* ---------------- 类型 ---------------- */
typedef enum
{
	TASK_IDLE,						//待机
	TASK_RUN,						//运行
	TASK_DONE						//完成停车
} TaskState_t;

/* ---------------- 函数 ---------------- */
void Task_Init(void);
void Task_Task(void);				//10ms周期调度

#endif

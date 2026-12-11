//控制层:任务状态机,决定待机/运行/停车,并输出目标速度
#ifndef __TASK_H
#define __TASK_H

#include "main.h"

//任务状态
typedef enum
{
	TASK_IDLE,		//待机,电机不动
	TASK_RUN,		//运行中,按路段给速度
	TASK_STOP,		//停车,电机不动
} TaskState_t;

void Task_Init(void);
void Task_Start(void);
void Task_Task(void);				//10ms周期调度
TaskState_t Task_GetState(void);	//调试用:读当前状态

#endif

//控制层:任务状态机,决定待机/运行/停车,并输出目标速度
#ifndef __TASK_H
#define __TASK_H

#include "main.h"

extern uint16_t flag_times;		//过线次数,全局只读

//任务状态
typedef enum
{
	TASK_IDLE,		//待机,电机不动
	TASK_RUN,		//运行中,按路段给速度
	TASK_DONE,		//到达终点(flag>=17),保持停车
} TaskState_t;

void Task_Init(void);
void Task_Task(void);				//10ms周期调度

#endif

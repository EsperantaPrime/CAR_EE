//控制层:任务调度框架,SysTick时分调度+状态机+任务表
#ifndef __SYS_H
#define __SYS_H

#include "main.h"
#include <stdint.h>

/* ---------------- 状态机 ---------------- */
typedef enum
{
	SYS_STATE_INITIAL = 0,				//初始化
	SYS_STATE_RUNNING					//运行
} SYS_STATE_E;

extern SYS_STATE_E g_system_state;		//当前系统状态

/* ---------------- 类型 ---------------- */
typedef struct
{
	uint8_t  state_id;					//所属状态
	uint32_t ready_flag;				//1=可执行
	uint32_t time_count;				//计时器当前值
	uint32_t time_reload;				//计时器重载值
	void (*task_function)(void);		//任务函数
} TaskComponent_T;

/* ---------------- 函数 ---------------- */
void SysInit(void);						//系统初始化
void SysRun(void);						//启动任务调度,不返回
void TaskTimeSliceManage(void);			//1ms时基,任务倒计时

#endif

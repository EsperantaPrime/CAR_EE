//控制层:任务调度框架,SysTick时分调度+状态机+任务表
#ifndef __SYS_H
#define __SYS_H

#include "main.h"
#include <stdint.h>

/* ---------------- 状态机 ---------------- */
typedef enum
{
	SYS_STA_INIT = 0,		//初始化
	SYS_STA_RUN,			//运行
	SYS_STA_DEBUG			//调试
} SYS_FLAG_STA_E;

extern SYS_FLAG_STA_E g_eSysFlagManage;	//当前系统状态

/* ---------------- 类型 ---------------- */
typedef struct
{
	uint8_t  SysStaID;			//所属状态
	uint32_t Run;				//1=可执行
	uint32_t TimCount;			//计时器当前值
	uint32_t TimRload;			//计时器重载值
	void (*pTaskFunc)(void);	//任务函数
} TaskComps_T;

/* ---------------- 函数 ---------------- */
void SysInit(void);				//系统初始化
void SysRun(void);				//启动任务调度,不返回
void TaskTimeSliceManage(void);	//1ms时基,任务倒计时

#endif

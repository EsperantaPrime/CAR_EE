//控制层:任务调度框架,SysTick时分调度+状态机+任务表,由main调用SysInit/SysRun
#ifndef __SYS_H
#define __SYS_H

#include "main.h"
#include <stdint.h>

/* =============================状态机============================= */
/* 状态机标志位 */
typedef enum
{
	SYS_STA_INIT = 0,		//初始化
	SYS_STA_DEBUG,			//调试:考核演示(12路灰度+编码器->OLED)
	SYS_STA_RUN,			//运行:H题正式跑
	SYS_STA_STOP,			//停止:刹车
	// --------
	SYS_STA_MAX_NUM			//状态机最大状态数
} SYS_FLAG_STA_E;

extern SYS_FLAG_STA_E g_eSysFlagManage;		//状态机标志位

/* 状态机对应的任务 */
typedef struct
{
	uint8_t  SysStaID;			//当前任务所属的状态机
	uint32_t Run;				//任务定时时间到了,可以开始执行
	uint32_t TimCount;			//任务计时器当前值
	uint32_t TimRload;			//任务计时器重载值
	void (*pTaskFunc)(void);	//该任务对应的函数
} TaskComps_T;

/* =============================系统函数============================= */
void SysInit(void);				//系统初始化(状态机+应用模块)
void SysRun(void);				//切到上电状态并开始任务调度(不返回)
void TaskTimeSliceManage(void);	//1ms时基:SysTick里对当前状态任务倒计时

#endif /* __SYS_H */

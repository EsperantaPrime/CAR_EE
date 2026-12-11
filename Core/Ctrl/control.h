//控制层:速度闭环调度,两路PID稳速,由main周期调用
#ifndef __CONTROL_H
#define __CONTROL_H

#include "main.h"
#include "pid.h"

//10ms调度标志,SysTick置位,main消费
extern volatile uint8_t g_control_flag;

//控制周期,单位秒,与10ms调度一致
#define CONTROL_PERIOD		0.01f

//初始化:装PID参数,启动PWM与编码器
void Control_Init(void);
//10ms周期任务:测速->PID->写电机
void Control_Task(void);
//设定左右轮目标速度,单位为每10ms编码器脉冲数
void Control_SetTarget(int16_t left,int16_t right);
//设定航向目标角度
void Control_SetAngle(float target);
//角度环强制使能:1=无条件启用,0=按丢线/压线自动判断
void Control_SetAngleEnable(uint8_t enable);



#endif

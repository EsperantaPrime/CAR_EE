//控制层:速度闭环调度,两路PID稳速,由main周期调用
#ifndef __CONTROL_H
#define __CONTROL_H

#include "main.h"
#include "pid.h"

//10ms调度标志,SysTick置位,main消费
extern volatile uint8_t g_control_flag;

//控制周期,单位秒,与10ms调度一致
#define CONTROL_PERIOD		0.01f

//可调参数:角度PD + 速度PID(左右轮共用),上电从EEPROM加载
typedef struct
{
	float angle_kp,angle_kd;		//角度环PD
	float vel_kp,vel_ki,vel_kd;		//速度环PID
} Param_t;

extern Param_t g_param;
//上电加载/掉电保存参数
void Param_Load(void);
void Param_Save(void);

//调试下发:读一行"名字=数值",匹配则改参数并存EEPROM,返回1
uint8_t Control_ParseParam(char *line);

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
//调试用:读当前目标航向角
float Control_GetAngleTarget(void);
//调试用:读左右轮目标速度
int16_t Control_GetTargetLeft(void);
int16_t Control_GetTargetRight(void);
//调试用:读左右轮本周期实测速度
int16_t Control_GetActualLeft(void);
int16_t Control_GetActualRight(void);
//调试用:读左右轮本周期送PID的目标速度(含差速修正)
int16_t Control_GetPidTargetLeft(void);
int16_t Control_GetPidTargetRight(void);
//调试用:读左右轮最近一次速度环PWM输出
int16_t Control_GetPwmLeft(void);
int16_t Control_GetPwmRight(void);

#endif

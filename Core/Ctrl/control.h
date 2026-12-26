//控制层:速度闭环调度,两路PID稳速,由main周期调用
#ifndef __CONTROL_H
#define __CONTROL_H

#include "main.h"
#include "pid.h"

//控制周期,单位秒,与10ms调度一致
#define CONTROL_PERIOD		0.01f

//可调参数:角度PD + 速度PID(左右轮共用),上电从EEPROM加载
typedef struct
{
	float angle_kp,angle_kd;		//角度环PD
	float vel_kp,vel_ki,vel_kd;		//速度环PID
} Param_t;

extern Param_t g_param;
#define PARAM_FLAG	0xB2	//EEPROM参数有效标志(0xB2:0xB1旧速度环参数作废,改由宏给定)
//上电加载/掉电保存参数
void Param_Load(void);
void Param_Save(void);

//调试下发:读一行"名字=数值",匹配则改参数并存EEPROM,返回1
uint8_t Control_ParseParam(char *line);

//初始化:装PID参数,启动PWM与编码器
void Control_Init(void);
//10ms周期任务:测速->PID->写电机
void Control_Task(void);
//控制环运行开关:1=主菜单允许SysTick 10ms中断执行,0=子菜单暂停
void Control_SetRun(uint8_t enable);
//1ms中断入口:SysTick调用,内部10分频执行Control_Task
void Control_1msTick(void);
//设定左右轮目标速度,单位为每10ms编码器脉冲数
void Control_SetTarget(int16_t left,int16_t right);
//设定航向目标角度
void Control_SetAngle(float target);
//原地转模式开关:1=一停一进原地转(基准0,只靠角度环offset),0=正常差速
void Control_SetPivot(uint8_t enable);
//停车/暂停:清速度环PID状态、清编码器残留计数并刹车
void Control_Stop(void);
//暂停期间每拍清编码器计数,防累积/溢出
void Control_FlushEncoder(void);
//航向取零:以当前Yaw为0度,并复位角度环微分基准
void Control_SetYawZero(void);
//读相对航向角:Yaw减零位,回绕到(-135,225]度
float Control_GetYaw(void);
//调试用:读当前目标航向角
float Control_GetAngleTarget(void);
//调试用:读左右轮目标速度
int16_t Control_GetTargetLeft(void);
int16_t Control_GetTargetRight(void);
//调试用:读左右轮本周期实测速度
int16_t Control_GetActualLeft(void);
int16_t Control_GetActualRight(void);
//调试用:读最近一拍角度环差速/循迹修正(定位左右差速来源)
int16_t Control_GetOffset(void);
int16_t Control_GetCorrect(void);
//定标用:清累计脉冲 / 读累计脉冲(左/右轮)
void Control_ResetPulse(void);
void Control_GetPulse(uint32_t *l,uint32_t *r);

#endif

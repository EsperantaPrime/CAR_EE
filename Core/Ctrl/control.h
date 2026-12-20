//控制层:速度闭环调度,两路PID稳速,由main周期调用
#ifndef __CONTROL_H
#define __CONTROL_H

#include "main.h"
#include "pid.h"

//控制周期,单位秒,与10ms调度一致
#define CONTROL_PERIOD		0.01f

//循迹调参总开关:1=纯循迹测试模式(关角度环/分段剧本,固定速度只跑循迹)
//调完LINE_KP/LINE_KD后改0恢复完整H题逻辑
#define LINE_TUNE		1
#define LINE_TUNE_SPEED	30	//纯循迹测试基准速度,脉冲/10ms

//可调参数:角度PD + 速度PID(左右轮共用),上电从EEPROM加载
typedef struct
{
	float angle_kp,angle_kd;		//角度环PD
	float vel_kp,vel_ki,vel_kd;		//速度环PID
} Param_t;

extern Param_t g_param;
#define PARAM_FLAG	0xA9	//EEPROM参数有效标志(0xA9:角度Kp=-0.2,旧参数作废)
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

#endif

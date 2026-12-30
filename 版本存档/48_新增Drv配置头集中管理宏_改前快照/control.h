//控制层:速度闭环调度,左右轮PID与角度环/循迹差速
#ifndef __CONTROL_H
#define __CONTROL_H

#include "main.h"
#include "pid.h"

/* ---------------- 宏定义 ---------------- */
#define CONTROL_PERIOD		0.01f	//控制周期,单位s
#define PARAM_FLAG			0xB2	//EEPROM参数有效标志

/* ---------------- 类型 ---------------- */
typedef struct
{
	float angle_proportional_gain,angle_derivative_gain;		//角度环PD
	float velocity_proportional_gain,velocity_integral_gain,velocity_derivative_gain;		//速度环PID
} Param_t;

/* ---------------- 外部变量 ---------------- */
extern Param_t g_parameters;

/* ---------------- 函数 ---------------- */
void Param_Load(void);								//上电从EEPROM加载参数
void Param_Save(void);								//参数存入EEPROM
uint8_t Control_ParseParam(char *line);				//解析"名字=数值"参数命令

void Control_Init(void);							//初始化PID/PWM/编码器/OLED/菜单
void Control_Task(void);							//10ms控制拍
void Control_SetRun(uint8_t enable);				//控制环运行开关,0=暂停
void Control_1msTick(void);							//SysTick入口,10分频执行Control_Task

void Control_SetTarget(int16_t left,int16_t right);//设左右轮目标速度,单位脉冲/10ms
void Control_SetAngle(float target);				//设目标航向角
void Control_SetAngleEnable(uint8_t enable);		//弧线段角度环强制使能
void Control_SetPivot(uint8_t enable);				//原地转模式开关
void Control_Stop(void);							//停车:清PID/计数/目标并刹车
void Control_FlushEncoder(void);					//清编码器计数
void Control_SetYawZero(void);						//以当前Yaw为0度
float Control_GetYaw(void);							//读相对航向角

float Control_GetAngleTarget(void);					//读目标航向角
int16_t Control_GetTargetLeft(void);				//读左轮目标速度
int16_t Control_GetTargetRight(void);				//读右轮目标速度
int16_t Control_GetActualLeft(void);				//读左轮实测速度
int16_t Control_GetActualRight(void);				//读右轮实测速度
int16_t Control_GetOffset(void);					//读角度环差速
int16_t Control_GetCorrect(void);					//读循迹修正
uint32_t Control_GetOdo(void);						//读定长里程,左右平均脉冲
void Control_ResetOdo(void);						//清定长里程

#endif

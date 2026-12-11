#pragma once

typedef struct 
{
	//PID参量定义
	float Kp;
	float Ki;
	float Kd;
	float K2;				//二次项系数
	
	float integral_sum;		//积分和
	float differential;		//微分
	float last_err; 		//上次误差
	float last_actual;		//上次测量值
	float dead_zone;		//死区
	
	float output;			//输出
	
	//输出上下限
	float out_min;
  	float out_max;
	
	//积分上下限，防止过大
	float integral_min;
  float integral_max;

}PID;

void PID_Init(PID *pid, float Kp, float Ki, float Kd,float K2, float out_min, float out_max);
void PID_Reset(PID *pid);
void PID_SetParameter(PID *pid,float Kp, float Ki, float Kd,float K2);
void PID_SetLimit(PID *pid, float out_min, float out_max);
/* 积分限幅与输出限幅分开设置 */
void PID_SetIntegralLimit(PID *pid, float integral_min, float integral_max);
void PID_SetDeadzone(PID *pid, float dead_zone);
float PID_Calc(PID *pid, float target, float actual, float period);


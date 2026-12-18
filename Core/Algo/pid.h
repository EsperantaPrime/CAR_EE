#pragma once

typedef struct 
{
	//PID参量定义
	float Kp;
	float Ki;
	float Kd;
	
	float last_err; 		//上次误差 e(k-1)
	float last_err2;		//上上次误差 e(k-2)
	float dead_zone;		//死区
	
	float output;			//当前累加输出(增量式)
	
	//输出上下限
	float out_min;
  	float out_max;

}PID;

void PID_Init(PID *pid, float Kp, float Ki, float Kd, float out_min, float out_max);
void PID_SetParameter(PID *pid,float Kp, float Ki, float Kd);
float PID_Calc(PID *pid, float target, float actual, float period);


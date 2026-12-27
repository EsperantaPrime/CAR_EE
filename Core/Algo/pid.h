//算法层:增量式PID
#pragma once

/* ---------------- 类型 ---------------- */
typedef struct
{
	float Kp;				//比例系数
	float Ki;				//积分系数
	float Kd;				//微分系数
	float last_err;			//上次误差 e(k-1)
	float last_err2;		//上上次误差 e(k-2)
	float dead_zone;		//死区
	float output;			//当前输出(增量累加)
	float out_min;			//输出下限
	float out_max;			//输出上限
} PID;

/* ---------------- 函数 ---------------- */
void PID_Init(PID *pid, float Kp, float Ki, float Kd, float out_min, float out_max);
void PID_SetParameter(PID *pid, float Kp, float Ki, float Kd);
float PID_Calc(PID *pid, float target, float actual, float period);

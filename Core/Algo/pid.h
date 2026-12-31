//算法层:增量式PID
#pragma once

/* ---------------- 类型 ---------------- */
typedef struct
{
	float proportional_gain;				//比例系数
	float integral_gain;					//积分系数
	float derivative_gain;					//微分系数
	float last_error;						//上次误差 e(k-1)
	float second_last_error;				//上上次误差 e(k-2)
	float dead_zone;						//死区
	float output;							//当前输出(增量累加)
	float output_minimum;					//输出下限
	float output_maximum;					//输出上限
} PID;

/* ---------------- 函数 ---------------- */
void PID_Init(PID *pid, float proportional_gain, float integral_gain, float derivative_gain, float output_minimum, float output_maximum);
void PID_SetParameter(PID *pid, float proportional_gain, float integral_gain, float derivative_gain);
float PID_Calc(PID *pid, float target, float actual, float period);

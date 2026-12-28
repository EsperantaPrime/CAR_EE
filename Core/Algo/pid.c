//算法层:增量式PID,不依赖器件头文件
#include "pid.h"
#include <math.h>
#include <stddef.h>

//装入PID参数与输出上下限
void PID_Init(PID *pid, float proportional_gain, float integral_gain, float derivative_gain, float output_minimum, float output_maximum)
{
	pid->proportional_gain = proportional_gain;
	pid->integral_gain = integral_gain;
	pid->derivative_gain = derivative_gain;

	pid->last_error = 0.0f;
	pid->second_last_error = 0.0f;
	pid->output = 0.0f;
	pid->dead_zone = 0.0f;

	pid->output_minimum = output_minimum;
	pid->output_maximum = output_maximum;
}

//仅改PID三项参数
void PID_SetParameter(PID *pid, float proportional_gain, float integral_gain, float derivative_gain)
{
	pid->proportional_gain = proportional_gain;
	pid->integral_gain = integral_gain;
	pid->derivative_gain = derivative_gain;
}

//增量式PID:输出=上拍输出+Δu,限幅后返回
float PID_Calc(PID *pid, float target, float actual, float period)
{
	float error,delta_output, output;

	if (pid == NULL) return 0.0f;
	if (!(period > 0.0f && period <= 0.1f)) return 0.0f;		//非法周期

	error = target - actual;

	if (!(error >= -100000.0f && error <= 100000.0f)) return 0.0f;	//非有限误差
	if (fabsf(error) < pid->dead_zone) error = 0.0f;

	//Δu = proportional_gain(e-e') + integral_gain*e*dt + derivative_gain*(e-2e'+e'')/dt
	delta_output = pid->proportional_gain * (error - pid->last_error)
	   + pid->integral_gain * error * period
	   + pid->derivative_gain * (error - 2.0f * pid->last_error + pid->second_last_error) / period;

	output = pid->output + delta_output;
	if (output > pid->output_maximum) output = pid->output_maximum;
	if (output < pid->output_minimum) output = pid->output_minimum;

	pid->output = output;
	pid->second_last_error = pid->last_error;
	pid->last_error = error;

	return pid->output;
}

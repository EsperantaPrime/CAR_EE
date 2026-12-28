//控制层:循迹修正,增量式PID
#include "line.h"

static float last_error = 0.0f;		//上次误差 e(k-1)
static float second_last_error = 0.0f;	//上上次误差 e(k-2)
static float correction_output = 0.0f;		//当前输出

//清PID历史与输出
void Line_Reset(void)
{
	last_error = 0.0f;
	second_last_error = 0.0f;
	correction_output = 0.0f;
}

//算循迹修正:误差=weighted_position/1000,单位路(-10~+10)
int16_t Line_GetCorrection(Sensor_Data *data)
{
	float error,delta_correction;

	if(data->line_present == 0)
	{
		return (int16_t)correction_output;	//丢线:不清历史,保持上次修正,换段由任务层清
	}

	error = (float)data->weighted_position / 1000.0f;
	//Δu = Kp(error-error') + Ki*error*dt + Kd*(error-2e'+error'')/dt
	delta_correction = LINE_PROPORTIONAL_GAIN * (error - last_error)
	   + LINE_INTEGRAL_GAIN * error * LINE_PERIOD
	   + LINE_DERIVATIVE_GAIN * (error - 2.0f*last_error + second_last_error) / LINE_PERIOD;

	correction_output += delta_correction;
	if(correction_output > LINE_CORRECTION_MAXIMUM) correction_output = LINE_CORRECTION_MAXIMUM;
	if(correction_output < -LINE_CORRECTION_MAXIMUM) correction_output = -LINE_CORRECTION_MAXIMUM;

	second_last_error = last_error;
	last_error = error;
	return (int16_t)correction_output;
}

//控制层:循迹修正,增量式PID
#include "line.h"

static float e_last = 0.0f;		//上次误差 e(k-1)
static float e_last2 = 0.0f;	//上上次误差 e(k-2)
static float corr = 0.0f;		//当前输出

//清PID历史与输出
void Line_Reset(void)
{
	e_last = 0.0f;
	e_last2 = 0.0f;
	corr = 0.0f;
}

//算循迹修正:误差=position/1000,单位路(-10~+10)
int16_t Line_GetCorrection(Sensor_Data *data)
{
	float e,du;

	if(data->present == 0)
	{
		return (int16_t)corr;	//丢线:不清历史,保持上次修正,换段由任务层清
	}

	e = (float)data->position / 1000.0f;
	//Δu = Kp(e-e') + Ki*e*dt + Kd*(e-2e'+e'')/dt
	du = LINE_KP * (e - e_last)
	   + LINE_KI * e * LINE_PERIOD
	   + LINE_KD * (e - 2.0f*e_last + e_last2) / LINE_PERIOD;

	corr += du;
	if(corr > LINE_CORR_MAX) corr = LINE_CORR_MAX;
	if(corr < -LINE_CORR_MAX) corr = -LINE_CORR_MAX;

	e_last2 = e_last;
	e_last = e;
	return (int16_t)corr;
}

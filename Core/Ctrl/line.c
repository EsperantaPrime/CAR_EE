//循迹控制:读灰度传感器,算偏差,输出左右轮差速修正(增量式PID)
#include "line.h"

static float e_last = 0.0f;	//上次误差 e(k-1)
static float e_last2 = 0.0f;	//上上次误差 e(k-2)
static float corr = 0.0f;	//当前累加修正输出

//清PID历史与输出
void Line_Reset(void)
{
	e_last = 0.0f;
	e_last2 = 0.0f;
	corr = 0.0f;
}

int16_t Line_GetCorrection(Sensor_Data *data)
{
	float e,du;

	if(data->present == 0)
	{
		Line_Reset();		//丢线:修正归0并清历史
		return 0;
	}

	e = (float)data->position / 1000.0f;	//误差,单位:路(-4.5最左~+5.5最右)
	//入弧首拍(e_last=0)也带比例项KP*e,立刻有修正量,不再只靠积分慢建立
	//增量式:Δu = Kp*(e-e') + Ki*e*dt + Kd*(e-2e'+e'')/dt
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

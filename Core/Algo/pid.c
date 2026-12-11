/* 纯算法模块：不依赖器件头文件 */
#include "pid.h"
#include <math.h>
#include <stddef.h>

//PID初始化：装入参数和上下限
void PID_Init(PID *pid, float Kp, float Ki, float Kd, float K2, float out_min, float out_max)
{
    pid->Kp = Kp;
    pid->Ki = Ki;
    pid->Kd = Kd;
	pid->K2 = K2;		//二次项系数


    pid->integral_sum = 0.0f;		//积分清零
    pid->last_err = 0.0f;				//上次误差清零
    pid->last_actual = 0.0f;		//上次测量值清零
    pid->output = 0.0f;					//输出清零
	pid->dead_zone = 0.0f;		//死区清零
	pid->differential = 0.0f;	//微分清零
	
    pid->out_min = out_min;		//输出下限
    pid->out_max = out_max;		//输出上限
	
	pid->integral_min = out_min;	//积分下限
    pid->integral_max = out_max;	//积分上限
	
}


//复位数值：只清历史值不改参数
void PID_Reset(PID *pid)
{
    pid->integral_sum = 0.0f;
    pid->last_err = 0.0f;
    pid->last_actual = 0.0f;
    pid->output = 0.0f;
	pid->differential = 0.0f;

}

//单独改PID四个参数
void PID_SetParameter(PID *pid,float Kp, float Ki, float Kd,float K2)
{	
	pid->Kp = Kp;
    pid->Ki = Ki;
    pid->Kd = Kd;
	pid->K2 = K2;
}
//单独改输出上下限
void PID_SetLimit(PID *pid, float out_min, float out_max)
{
	pid->out_max = out_max;
	pid->out_min = out_min;
	pid->integral_max = out_max;
	pid->integral_min = out_min;
}
// 单独改积分限幅
void PID_SetIntegralLimit(PID *pid, float integral_min, float integral_max)
{
	if (pid == NULL) return;
	pid->integral_min = integral_min;
	pid->integral_max = integral_max;
	if (pid->integral_sum < integral_min) pid->integral_sum = integral_min;
	if (pid->integral_sum > integral_max) pid->integral_sum = integral_max;
}

//单独改死区
void PID_SetDeadzone(PID *pid, float dead_zone)
{	
	pid->dead_zone = dead_zone;
}

// PID 计算
float PID_Calc(PID *pid, float target, float actual, float period)
{
    float error, derivative, candidate, output;

    if (pid == NULL) return 0.0f;
    /* 非法 dt / 非有限误差直接拒算 */
    if (!(period > 0.0f && period <= 0.1f)) return 0.0f;

    error = target - actual;

    if (!(error >= -100000.0f && error <= 100000.0f)) return 0.0f;
    if (fabsf(error) < pid->dead_zone) error = 0.0f;

    //微分先行（对测量值求导）+ 一阶低通
    derivative = -(actual - pid->last_actual) / period;
    pid->differential = 0.7f * pid->differential + 0.3f * derivative;

    //换向清积分:积分量与误差反号,清掉旧方向残留
    if (pid->integral_sum * error < 0.0f) pid->integral_sum = 0.0f;

    candidate = pid->integral_sum + error * period;
    if (candidate > pid->integral_max) candidate = pid->integral_max;
    if (candidate < pid->integral_min) candidate = pid->integral_min;

    output = pid->Kp * error
           + pid->Ki * candidate
           + pid->Kd * pid->differential
		   + pid->K2 * error * fabsf(error);	;

    if (!((output > pid->out_max && error > 0.0f) ||
          (output < pid->out_min && error < 0.0f)))
    {
        pid->integral_sum = candidate;
    }

    if (output > pid->out_max) output = pid->out_max;
    if (output < pid->out_min) output = pid->out_min;

    pid->output = output;
    pid->last_err = error;
    pid->last_actual = actual;

    return pid->output;
}		

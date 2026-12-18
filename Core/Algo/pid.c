/* 纯算法模块：不依赖器件头文件 */
#include "pid.h"
#include <math.h>
#include <stddef.h>

//PID初始化：装入参数和上下限
void PID_Init(PID *pid, float Kp, float Ki, float Kd, float out_min, float out_max)
{
    pid->Kp = Kp;
    pid->Ki = Ki;
    pid->Kd = Kd;

    pid->last_err = 0.0f;			//上次误差清零
	pid->last_err2 = 0.0f;			//上上次误差清零
    pid->output = 0.0f;				//输出清零
	pid->dead_zone = 0.0f;			//死区清零

    pid->out_min = out_min;			//输出下限
    pid->out_max = out_max;			//输出上限
}

//单独改PID三个参数
void PID_SetParameter(PID *pid,float Kp, float Ki, float Kd)
{
	pid->Kp = Kp;
    pid->Ki = Ki;
    pid->Kd = Kd;
}

// PID 计算(增量式):输出 = 上拍输出 + Δu,限幅后直接给PWM
float PID_Calc(PID *pid, float target, float actual, float period)
{
    float error,du, output;

    if (pid == NULL) return 0.0f;
    /* 非法 dt / 非有限误差直接拒算 */
    if (!(period > 0.0f && period <= 0.1f)) return 0.0f;

    error = target - actual;

    if (!(error >= -100000.0f && error <= 100000.0f)) return 0.0f;
    if (fabsf(error) < pid->dead_zone) error = 0.0f;

    //Δu = Kp(e-e') + Ki*e*dt + Kd*(e-2e'+e'')/dt
    du = pid->Kp * (error - pid->last_err)
       + pid->Ki * error * period
       + pid->Kd * (error - 2.0f * pid->last_err + pid->last_err2) / period;

	output = pid->output + du;
    if (output > pid->out_max) output = pid->out_max;
    if (output < pid->out_min) output = pid->out_min;

    pid->output = output;
	pid->last_err2 = pid->last_err;	//先挪旧值,再更新本拍误差
    pid->last_err = error;

    return pid->output;
}

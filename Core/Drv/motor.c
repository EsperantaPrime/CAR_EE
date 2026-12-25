//硬件层:电机驱动,方向脚电平与PWM占空比,对外只暴露带符号的设定值
#include "motor.h"
#include "tim.h"

//PID输出量程上限(0~999)
#define MOTOR_PWM_MAX		999

//TIM4 ARR值(32MHz/4/800=10kHz)
#define MOTOR_PWM_TOP		799

//启动死区:15%*800=120,同原150/999
#define MOTOR_DEAD_ZONE		120

//限幅
static int16_t Motor_Limit(int16_t pwm)
{
	if(pwm > MOTOR_PWM_MAX) pwm = MOTOR_PWM_MAX;
	if(pwm < -MOTOR_PWM_MAX) pwm = -MOTOR_PWM_MAX;
	return pwm;
}

//设置单路电机:ch=0为A路,ch=1为B路
static void Motor_SetOne(uint16_t ch,int16_t pwm)
{
	uint16_t duty;

	pwm = Motor_Limit(pwm);
	duty = (uint16_t)(pwm > 0 ? pwm : -pwm);
	if(duty > 0)
	{
		//线性映射
		duty = MOTOR_DEAD_ZONE + (MOTOR_PWM_TOP - MOTOR_DEAD_ZONE) * duty / MOTOR_PWM_MAX;
	}

	//实测物理接线左右反:软件left对应物理左轮=CH4/PB9+PB12/PB13
	//软件right对应物理右轮=CH3/PB8+PB14/PB15(整块对调,方向极性与各自轮保持)
	if(ch == left)
	{
		if(pwm > 0)
		{
			HAL_GPIO_WritePin(GPIOB,GPIO_PIN_13,GPIO_PIN_SET);
			HAL_GPIO_WritePin(GPIOB,GPIO_PIN_12,GPIO_PIN_RESET);
		}
		else if(pwm < 0)
		{
			HAL_GPIO_WritePin(GPIOB,GPIO_PIN_13,GPIO_PIN_RESET);
			HAL_GPIO_WritePin(GPIOB,GPIO_PIN_12,GPIO_PIN_SET);
		}
		else
		{
			HAL_GPIO_WritePin(GPIOB,GPIO_PIN_13,GPIO_PIN_SET);
			HAL_GPIO_WritePin(GPIOB,GPIO_PIN_12,GPIO_PIN_SET);
		}
		__HAL_TIM_SET_COMPARE(&htim4,TIM_CHANNEL_4,duty);
	}
	else
	{
		if(pwm > 0)
		{
			HAL_GPIO_WritePin(GPIOB,GPIO_PIN_14,GPIO_PIN_RESET);
			HAL_GPIO_WritePin(GPIOB,GPIO_PIN_15,GPIO_PIN_SET);
		}
		else if(pwm < 0)
		{
			HAL_GPIO_WritePin(GPIOB,GPIO_PIN_14,GPIO_PIN_SET);
			HAL_GPIO_WritePin(GPIOB,GPIO_PIN_15,GPIO_PIN_RESET);
		}
		else
		{
			//两方向脚同高,TB6612强制刹车
			HAL_GPIO_WritePin(GPIOB,GPIO_PIN_14,GPIO_PIN_SET);
			HAL_GPIO_WritePin(GPIOB,GPIO_PIN_15,GPIO_PIN_SET);
		}
		__HAL_TIM_SET_COMPARE(&htim4,TIM_CHANNEL_3,duty);
	}
}

//设置两路电机:正值正转,负值反转,0刹车
void Motor_SetPWM(int16_t pwma,int16_t pwmb)
{
	Motor_SetOne(left,pwma);
	Motor_SetOne(right,pwmb);
}

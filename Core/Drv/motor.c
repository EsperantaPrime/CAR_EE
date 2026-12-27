//驱动层:电机驱动,TB6612方向脚+PWM
#include "motor.h"
#include "tim.h"

/* ---------------- 宏定义 ---------------- */
#define MOTOR_PWM_MAX		999		//PWM量程上限
#define MOTOR_PWM_TOP		799		//TIM4 ARR,64MHz/4/800=20kHz
#define MOTOR_DEAD_ZONE		120		//启动死区,约15%占空比

/* ---------------- 内部函数 ---------------- */
//限幅
static int16_t Motor_Limit(int16_t pwm)
{
	if(pwm > MOTOR_PWM_MAX) pwm = MOTOR_PWM_MAX;
	if(pwm < -MOTOR_PWM_MAX) pwm = -MOTOR_PWM_MAX;
	return pwm;
}

//设置单路电机:left=CH4/PB9+PB12/PB13,right=CH3/PB8+PB14/PB15
static void Motor_SetOne(uint16_t ch,int16_t pwm)
{
	uint16_t duty;

	pwm = Motor_Limit(pwm);
	duty = (uint16_t)(pwm > 0 ? pwm : -pwm);
	if(duty > 0)
	{
		duty = MOTOR_DEAD_ZONE + (MOTOR_PWM_TOP - MOTOR_DEAD_ZONE) * duty / MOTOR_PWM_MAX;
	}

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
			HAL_GPIO_WritePin(GPIOB,GPIO_PIN_14,GPIO_PIN_SET);
			HAL_GPIO_WritePin(GPIOB,GPIO_PIN_15,GPIO_PIN_SET);
		}
		__HAL_TIM_SET_COMPARE(&htim4,TIM_CHANNEL_3,duty);
	}
}

/* ---------------- 接口 ---------------- */
//设两路电机:正值正转,负值反转,0刹车
void Motor_SetPWM(int16_t pwma,int16_t pwmb)
{
	Motor_SetOne(left,pwma);
	Motor_SetOne(right,pwmb);
}

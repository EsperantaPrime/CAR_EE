//驱动层:电机驱动,TB6612方向脚+PWM
#include "motor.h"
#include "tim.h"

/* ---------------- 宏定义 ---------------- */
#define MOTOR_PULSE_WIDTH_MAXIMUM		999			//PWM量程上限
#define MOTOR_PULSE_PERIOD				799			//TIM4 ARR,64MHz/4/800=20kHz
#define MOTOR_DEAD_ZONE					120			//启动死区,约15%占空比

/* ---------------- 内部函数 ---------------- */
//限幅
static int16_t Motor_Limit(int16_t pulse_width)
{
	if(pulse_width > MOTOR_PULSE_WIDTH_MAXIMUM) pulse_width = MOTOR_PULSE_WIDTH_MAXIMUM;
	if(pulse_width < -MOTOR_PULSE_WIDTH_MAXIMUM) pulse_width = -MOTOR_PULSE_WIDTH_MAXIMUM;
	return pulse_width;
}

//设置单路电机:left=CH4/PB9+PB12/PB13,right=CH3/PB8+PB14/PB15
static void Motor_SetOne(uint16_t channel,int16_t pulse_width)
{
	uint16_t duty_cycle;

	pulse_width = Motor_Limit(pulse_width);
	duty_cycle = (uint16_t)(pulse_width > 0 ? pulse_width : -pulse_width);
	if(duty_cycle > 0)
	{
		duty_cycle = MOTOR_DEAD_ZONE + (MOTOR_PULSE_PERIOD - MOTOR_DEAD_ZONE) * duty_cycle / MOTOR_PULSE_WIDTH_MAXIMUM;
	}

	if(channel == left)
	{
		if(pulse_width > 0)
		{
			HAL_GPIO_WritePin(GPIOB,GPIO_PIN_13,GPIO_PIN_SET);
			HAL_GPIO_WritePin(GPIOB,GPIO_PIN_12,GPIO_PIN_RESET);
		}
		else if(pulse_width < 0)
		{
			HAL_GPIO_WritePin(GPIOB,GPIO_PIN_13,GPIO_PIN_RESET);
			HAL_GPIO_WritePin(GPIOB,GPIO_PIN_12,GPIO_PIN_SET);
		}
		else
		{
			HAL_GPIO_WritePin(GPIOB,GPIO_PIN_13,GPIO_PIN_SET);
			HAL_GPIO_WritePin(GPIOB,GPIO_PIN_12,GPIO_PIN_SET);
		}
		__HAL_TIM_SET_COMPARE(&htim4,TIM_CHANNEL_4,duty_cycle);
	}
	else
	{
		if(pulse_width > 0)
		{
			HAL_GPIO_WritePin(GPIOB,GPIO_PIN_14,GPIO_PIN_RESET);
			HAL_GPIO_WritePin(GPIOB,GPIO_PIN_15,GPIO_PIN_SET);
		}
		else if(pulse_width < 0)
		{
			HAL_GPIO_WritePin(GPIOB,GPIO_PIN_14,GPIO_PIN_SET);
			HAL_GPIO_WritePin(GPIOB,GPIO_PIN_15,GPIO_PIN_RESET);
		}
		else
		{
			HAL_GPIO_WritePin(GPIOB,GPIO_PIN_14,GPIO_PIN_SET);
			HAL_GPIO_WritePin(GPIOB,GPIO_PIN_15,GPIO_PIN_SET);
		}
		__HAL_TIM_SET_COMPARE(&htim4,TIM_CHANNEL_3,duty_cycle);
	}
}

/* ---------------- 接口 ---------------- */
//设两路电机:正值正转,负值反转,0刹车
void Motor_SetPWM(int16_t left_pulse_width,int16_t right_pulse_width)
{
	Motor_SetOne(left,left_pulse_width);
	Motor_SetOne(right,right_pulse_width);
}

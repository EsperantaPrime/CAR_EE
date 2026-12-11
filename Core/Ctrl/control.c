//控制层:速度闭环调度,两路PID稳速,由main周期调用
#include "control.h"
#include "motor.h"
#include "encoder.h"
#include "tim.h"
#include "oled.h"
#include "sensor.h"
#include "line.h"
#include "key.h"
#include "menu.h"
#include "imu.h"  
#include "mode.h"

//角度环参数,实车标定
#define ANGLE_KP        0.4f    //比例:每度误差的差速量
#define ANGLE_KD        100.0f  //微分:抑制过冲
#define ANGLE_LIMIT     10      //差速限幅,防止一侧倒转

//10ms调度标志
volatile uint8_t g_control_flag = 0;

//左右轮PID实例
static PID g_pid_left;
static PID g_pid_right;
//12路传感器采样数据
static Sensor_Data g_sensor;

static float target_angle_target = 0.0f;  //目标航向,单位度
static float last_bias = 0.0f;   		  //上次误差,算微分用
static uint8_t angle_enable_flag = 0;	  //角度环强制使能标志

//目标速度,单位:每10ms编码器脉冲数
static int16_t g_target_left = 0;
static int16_t g_target_right = 0;


//角度环:输出左右轮差速量,单位脉冲/10ms
static int16_t Angle_GetOffset(void)
{
	float bias,rate,out;

	bias = target_angle_target - IMU_GetYaw();       //角度误差
	if(bias < -180.0f) bias += 360.0f;          //跨0修正
	if(bias > 180.0f) bias -= 360.0f;

	rate = bias - last_bias;                  //微分项
	last_bias = bias;

	out = ANGLE_KP*bias + ANGLE_KD*rate;        //PD
	if(out > ANGLE_LIMIT) out = ANGLE_LIMIT;    //限幅,防倒转
	if(out < -ANGLE_LIMIT) out = -ANGLE_LIMIT;
	return (int16_t)out;
}

//初始化:配置PID,启动PWM与编码器
void Control_Init(void)
{
	Key_Init();
	//位置式PID参数,实车需标定
	//Kp=0.5,Ki=0.05,Kd=0,输出限幅±999对应PWM占空比
	PID_Init(&g_pid_left,30.0f,3.0f,5.0f,0.0f,-999.0f,999.0f);
	PID_Init(&g_pid_right,30.0f,3.0f,5.0f,0.0f,-999.0f,999.0f);

	//启动两路PWM输出,TIM4_CH3=PB8左轮,TIM4_CH4=PB9右轮
	HAL_TIM_PWM_Start(&htim4,TIM_CHANNEL_3);
	HAL_TIM_PWM_Start(&htim4,TIM_CHANNEL_4);

	//启动两路编码器计数
	Encoder_Init();

	//初始化12路红外,未初始化时读到的电平无效
	Sensor_Init();

	//OLED初始化后直接进入菜单,由菜单负责刷屏
	OLED_Init();
	Menu_Init();
}

//10ms周期任务:读编码器->PID->写电机
//10ms周期任务:读传感器->算循迹修正->读编码器->PID->写电机
void Control_Task(void)
{
	int16_t cnt_left,cnt_right;
	int16_t correct,offset;
	int16_t target_left,target_right;
	float pwm_left,pwm_right;

	Sensor_Read(&g_sensor);
	correct = Line_GetCorrection(&g_sensor);

	//丢线=直线段用角度环,压线=弧段用循迹环,二者互斥
	if((flag_times)%2 > 0 || angle_enable_flag == 1) offset = Angle_GetOffset();
	else offset = 0;

	//差速叠加:左减右加(角度),左加右减(循迹)
	target_left  = g_target_left  - offset + correct;
	target_right = g_target_right + offset - correct;

	//H题只能前进:目标钳到非负,防满偏时一侧倒转
	if(target_left < 0) target_left = 0;
	if(target_right < 0) target_right = 0;

	cnt_left  = Encoder_ReadClear(left);
	cnt_right = Encoder_ReadClear(right);

	pwm_left  = PID_Calc(&g_pid_left, (float)target_left, (float)cnt_left, CONTROL_PERIOD);
	pwm_right = PID_Calc(&g_pid_right,(float)target_right,(float)cnt_right,CONTROL_PERIOD);

	Motor_SetPWM((int16_t)pwm_left,(int16_t)pwm_right);
}

//设定左右轮目标速度,单位:每10ms编码器脉冲数
void Control_SetTarget(int16_t left,int16_t right)
{
	g_target_left = left;
	g_target_right = right;
}

//设定航向目标角度,并清微分基准防切换时跳变
void Control_SetAngle(float target)
{
	target_angle_target = target;
	last_bias = 0.0f;
}

//角度环强制使能
void Control_SetAngleEnable(uint8_t enable)
{
	angle_enable_flag = enable;
}


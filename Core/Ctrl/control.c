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
#include "eeprom.h"
#include <string.h>
#include <stdlib.h>

#define ANGLE_LIMIT     10	
//速度环单测开关:1=屏蔽角度/循迹差速,只验证速度环;0=正常双环
#define SPEED_ONLY_TEST	1

//角度环参数
Param_t g_param = {0.4f,100.0f, 30.0f,3.0f,0.0f};	//默认值(速度环Kd=0:编码器计数噪声大,微分会把PWM打飞)
static const uint16_t PARAM_ADDR = 0;	//EEPROM存储起始地址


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
static int16_t g_actual_left = 0;
static int16_t g_actual_right = 0;
//速度反馈滑动窗:最近10拍(100ms)脉冲累计,数值与目标同尺度(0.1脉冲/10ms),压量化噪声
#define SPEED_WIN	10
static int16_t s_win_l[SPEED_WIN];
static int16_t s_win_r[SPEED_WIN];
static uint8_t s_win_idx = 0;
static int16_t s_win_sum_l = 0;
static int16_t s_win_sum_r = 0;
static int16_t g_pwm_left = 0;		//最近一次速度环PWM输出,调试显示用
static int16_t g_pwm_right = 0;
static int16_t g_pid_target_left = 0;	//本周期真正送PID的目标(含差速修正),调试显示用
static int16_t g_pid_target_right = 0;


//角度环:输出左右轮差速量,单位脉冲/10ms
static int16_t Angle_GetOffset(void)
{
	float bias,rate,out;

	bias = target_angle_target - IMU_GetYaw();       //角度误差
	if(bias < -180.0f) bias += 360.0f;          //跨0修正
	if(bias > 180.0f) bias -= 360.0f;

	rate = bias - last_bias;                  //微分项
	last_bias = bias;

	out = g_param.angle_kp*bias + g_param.angle_kd*rate;	//PD
	if(out > ANGLE_LIMIT) out = ANGLE_LIMIT;    //限幅,防倒转
	if(out < -ANGLE_LIMIT) out = -ANGLE_LIMIT;
	return (int16_t)out;
}

//初始化:配置PID,启动PWM与编码器
void Control_Init(void)
{
	Key_Init();
	//位置式PID参数,实车需标定
	//默认Kp=30,Ki=3,Kd=5,输出限幅±999对应PWM占空比,实车可VOFA在线改
	//速度环先只留PI:Kp=30,Ki=3,Kd=0(计数分辨率粗,微分项会放大噪声)
	PID_Init(&g_pid_left,30.0f,3.0f,0.0f,0.0f,-999.0f,999.0f);
	PID_Init(&g_pid_right,30.0f,3.0f,0.0f,0.0f,-999.0f,999.0f);
	Param_Load();		//上电加载EEPROM里调好的参数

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
	int16_t cnt_left,cnt_right,raw_left,raw_right;
	int16_t correct,offset;
	int16_t target_left,target_right;
	float pwm_left,pwm_right;

	Sensor_Read(&g_sensor);
	correct = Line_GetCorrection(&g_sensor);

	//丢线=直线段用角度环,压线=弧段用循迹环,二者互斥
	if((flag_times)%2 > 0 || angle_enable_flag == 1) offset = Angle_GetOffset();
	else offset = 0;
#if SPEED_ONLY_TEST
	offset = 0;		//单测速度环:屏蔽角度/循迹差速
	correct = 0;
#endif

	//差速叠加:左减右加(角度),左加右减(循迹)
	target_left  = g_target_left  - offset + correct;
	target_right = g_target_right + offset - correct;

	//基准速度为0(未发车/停车):不给差速修正,防上电被角度/循迹带出满速
	if(g_target_left == 0 && g_target_right == 0)
	{
		target_left = 0;
		target_right = 0;
	}

	//H题只能前进:目标钳到非负,防满偏时一侧倒转
	if(target_left < 0) target_left = 0;
	if(target_right < 0) target_right = 0;

	g_pid_target_left  = target_left;	//存下来供OLED调试显示
	g_pid_target_right = target_right;

	//编码器脉冲粗(1~3脉冲/10ms),10拍滑窗累计:1脉冲/10ms等价10计数,目标15/20同尺度
	raw_left  = Encoder_ReadClear(left);
	raw_right = Encoder_ReadClear(right);
	s_win_sum_l += raw_left  - s_win_l[s_win_idx];
	s_win_sum_r += raw_right - s_win_r[s_win_idx];
	s_win_l[s_win_idx] = raw_left;
	s_win_r[s_win_idx] = raw_right;
	s_win_idx++;
	if(s_win_idx >= SPEED_WIN) s_win_idx = 0;
	cnt_left  = s_win_sum_l;
	cnt_right = s_win_sum_r;
	g_actual_left  = cnt_left;
	g_actual_right = cnt_right;	//存本周期实测速度供VOFA读

	pwm_left  = PID_Calc(&g_pid_left, (float)target_left, (float)cnt_left, CONTROL_PERIOD);
	pwm_right = PID_Calc(&g_pid_right,(float)target_right,(float)cnt_right,CONTROL_PERIOD);
	g_pwm_left  = (int16_t)pwm_left;	//存下来供OLED调试显示
	g_pwm_right = (int16_t)pwm_right;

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

//上电加载:从EEPROM读5个float,首字节非0xA5则用默认值
//放在Control_Init()里,PID_Init之后调用
void Param_Load(void)
{
	uint8_t flag;
	if(AT24C02_ReadOneByte(PARAM_ADDR,&flag) != HAL_OK) return;
	if(flag != 0xA5) return;	//空片或无效,保留默认值
	AT24C02_ReadByte(PARAM_ADDR+1,(uint8_t *)&g_param,sizeof(Param_t));
	//把读回的速度参数推进两个PID实例
	PID_SetParameter(&g_pid_left, g_param.vel_kp,g_param.vel_ki,g_param.vel_kd,0.0f);
	PID_SetParameter(&g_pid_right,g_param.vel_kp,g_param.vel_ki,g_param.vel_kd,0.0f);
}

//保存到EEPROM:先写有效标志,再连续写5个float
void Param_Save(void)
{
	uint8_t flag = 0xA5;
	AT24C02_WriteOneByte(PARAM_ADDR,flag);
	HAL_Delay(5);
	AT24C02_WriteLongData(PARAM_ADDR+1,(uint8_t *)&g_param,sizeof(Param_t));
}

//解析一行参数命令:如"A_KP=0.5",匹配就改g_param并同步到PID,返回1
uint8_t Control_ParseParam(char *line)
{
	char name[8],*eq;
	uint8_t i;
	float v;

	eq = strchr(line,'=');
	if(eq==0) return 0;					//没有等号,不是参数命令
	i = 0;
	while(line+i<eq && i<7){ name[i]=line[i]; i++; }
	name[i] = '\0';
	v = (float)atof(eq+1);

	if(strcmp(name,"A_KP")==0) g_param.angle_kp = v;
	else if(strcmp(name,"A_KD")==0) g_param.angle_kd = v;
	else if(strcmp(name,"S_KP")==0) g_param.vel_kp = v;
	else if(strcmp(name,"S_KI")==0) g_param.vel_ki = v;
	else if(strcmp(name,"S_KD")==0) g_param.vel_kd = v;
	else return 0;

	//速度参数改了要同步进两个PID实例才生效
	PID_SetParameter(&g_pid_left, g_param.vel_kp,g_param.vel_ki,g_param.vel_kd,0.0f);
	PID_SetParameter(&g_pid_right,g_param.vel_kp,g_param.vel_ki,g_param.vel_kd,0.0f);
	Param_Save();
	return 1;
}

//调试用:读左右轮目标速度
int16_t Control_GetTargetLeft(void)
{
	return g_target_left;
}
int16_t Control_GetTargetRight(void)
{
	return g_target_right;
}

//调试用:读左右轮本周期实测速度
int16_t Control_GetActualLeft(void)
{
	return g_actual_left;
}
int16_t Control_GetActualRight(void)
{
	return g_actual_right;
}

//调试用:读当前目标航向角
float Control_GetAngleTarget(void)
{
	return target_angle_target;
}

//调试用:读左右轮本周期送PID的目标速度
int16_t Control_GetPidTargetLeft(void)
{
	return g_pid_target_left;
}
int16_t Control_GetPidTargetRight(void)
{
	return g_pid_target_right;
}

//调试用:读左右轮最近一次速度环PWM输出
int16_t Control_GetPwmLeft(void)
{
	return g_pwm_left;
}
int16_t Control_GetPwmRight(void)
{
	return g_pwm_right;
}

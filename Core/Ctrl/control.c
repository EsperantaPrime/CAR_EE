//控制层:速度闭环调度,左右轮PID与角度环/循迹差速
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
#include "task.h"
#include "eeprom.h"
#include <string.h>

/* ---------------- 宏定义 ---------------- */
#define ANGLE_LIMIT		12		//角度环输出限幅,单位脉冲/10ms(原10,随速度+25%取整)
#define PIVOT_SPEED		25		//原地转单轮目标速度,脉冲/10ms(原20,整体提速25%)
#define ANG_KP			(-1.25f)	//角度环比例(原-1.0,随速度+25%)
#define ANG_KD			(-25.0f)//角度环微分(原-20,随速度+25%)

#define VEL_KP			(5.0f)	//速度环比例
#define VEL_KI			(20.0f)	//速度环积分
#define VEL_KD			(0.0f)	//速度环微分

#define IMU_YAW_SIGN	1.0f	//右转为正,方向不符取-1.0f
#define YAW_JUMP_MIN	20.0f	//Yaw跳变判定最小阈值,单位度
#define YAW_JUMP_RATE	0.4f	//每ms允许转角,度/ms

/* ---------------- 变量 ---------------- */
Param_t g_param = {ANG_KP,ANG_KD,VEL_KP,VEL_KI,VEL_KD};	//当前参数
static const uint16_t PARAM_ADDR = 0;					//EEPROM存储起始地址

static PID g_pid_left;		//左轮PID
static PID g_pid_right;		//右轮PID
static Sensor_Data g_sensor;	//灰度采样

static float target_angle_target = 0.0f;	//目标航向角,单位度
static float yaw_zero = 0.0f;				//航向零位
static float last_bias = 0.0f;				//上次角度误差
static uint8_t s_pivot = 0;					//1=原地转模式
static uint8_t angle_enable_flag = 0;		//1=弧线段角度环使能

static int16_t g_target_left = 0;	//左轮目标速度,脉冲/10ms
static int16_t g_target_right = 0;	//右轮目标速度,脉冲/10ms
static int16_t g_actual_left = 0;	//左轮实测速度,脉冲/10ms
static int16_t g_actual_right = 0;	//右轮实测速度,脉冲/10ms
static int16_t g_dbg_offset = 0;	//角度环差速,调试用
static int16_t g_dbg_correct = 0;	//循迹修正,调试用
static uint32_t g_odo = 0;		//直段定长里程,左右平均脉冲累计

static uint8_t s_yaw_valid = 0;		//1=已有有效Yaw
static float s_yaw_last = 0.0f;		//上次有效Yaw
static uint32_t s_yaw_tick = 0;		//上次采样时刻,ms

static uint8_t s_ctrl_run = 0;		//控制环运行开关
static uint8_t s_ctrl_div = 0;		//1ms分频计数

/* ---------------- 航向滤波 ---------------- */
//原始Yaw带符号
static float Imu_YawRaw(void)
{
	return IMU_YAW_SIGN * Yaw();
}

//过滤器基准对齐当前原始Yaw
static void Imu_YawSync(void)
{
	s_yaw_last = Imu_YawRaw();
	s_yaw_tick = HAL_GetTick();
	s_yaw_valid = 1;
}

//抑制Yaw跳变,超限时保持上次值
static float Imu_Yaw(void)
{
	float raw,d,limit;
	uint32_t now,dt;

	if(s_yaw_valid == 0)
	{
		Imu_YawSync();
		return s_yaw_last;
	}
	raw = Imu_YawRaw();
	now = HAL_GetTick();
	dt = now - s_yaw_tick;
	s_yaw_tick = now;
	d = raw - s_yaw_last;
	if(d > 180.0f) d -= 360.0f;
	if(d < -180.0f) d += 360.0f;
	limit = YAW_JUMP_MIN + YAW_JUMP_RATE * (float)dt;
	if(d > limit || d < -limit)
	{
		return s_yaw_last;
	}
	s_yaw_last = raw;
	return raw;
}

/* ---------------- 角度环 ---------------- */
//输出左右轮差速量,单位脉冲/10ms
static int16_t Angle_GetOffset(void)
{
	float bias,rate,out;

	bias = target_angle_target - Control_GetYaw();
	rate = bias - last_bias;
	last_bias = bias;

	out = g_param.angle_kp*bias + g_param.angle_kd*rate;
	if(out > ANGLE_LIMIT) out = ANGLE_LIMIT;
	if(out < -ANGLE_LIMIT) out = -ANGLE_LIMIT;
	return (int16_t)out;
}

/* ---------------- 初始化与控制拍 ---------------- */
//初始化按键/PID/EEPROM/PWM/编码器/OLED/菜单
void Control_Init(void)
{
	Key_Init();
	PID_Init(&g_pid_left,VEL_KP,VEL_KI,VEL_KD,0.0f,999.0f);		//下限0,不反转
	PID_Init(&g_pid_right,VEL_KP,VEL_KI,VEL_KD,0.0f,999.0f);
	Param_Load();

	HAL_TIM_PWM_Start(&htim4,TIM_CHANNEL_3);	//左轮
	HAL_TIM_PWM_Start(&htim4,TIM_CHANNEL_4);	//右轮

	Encoder_Init();

	OLED_Init();
	Menu_Init();
	Line_Reset();
}

//10ms控制拍:灰度->差速->编码器->PID->电机
void Control_Task(void)
{
	int16_t cnt_left,cnt_right;
	int16_t correct,offset;
	int16_t target_left,target_right;
	float pwm_left,pwm_right;

	//待机保护:目标为0且非原地转时直接停机并清状态
	if(s_pivot == 0 && g_target_left == 0 && g_target_right == 0)
	{
		g_actual_left  = Encoder_ReadClear(left);
		g_actual_right = Encoder_ReadClear(right);
		PID_Init(&g_pid_left, g_param.vel_kp,g_param.vel_ki,g_param.vel_kd,0.0f,999.0f);
		PID_Init(&g_pid_right,g_param.vel_kp,g_param.vel_ki,g_param.vel_kd,0.0f,999.0f);
		Line_Reset();
		g_dbg_offset = 0;
		g_dbg_correct = 0;
		Motor_SetPWM(0,0);
		return;
	}

	Sensor_Read(&g_sensor);
	//两段都循迹,直段白地修正归0(弧段丢线保持)
	correct = Line_GetCorrection(&g_sensor);
	if(((flag_times % 2) != 0) && g_sensor.present == 0) correct = 0;

	//角度环:直段(奇)常开,弧段(偶)由angle_enable_flag按Yaw门限控制
	if(((flag_times % 2) != 0) || angle_enable_flag == 1) offset = Angle_GetOffset();
	else offset = 0;

	if(s_pivot == 0)
	{
		target_left  = g_target_left  - offset + correct;
		target_right = g_target_right + offset - correct;
	}
	else
	{
		//原地转:向目标角方向单轮前进,另一轮停(不反转)
		if(target_angle_target > Control_GetYaw())
		{
			target_left  = PIVOT_SPEED;
			target_right = 0;
		}
		else
		{
			target_left  = 0;
			target_right = PIVOT_SPEED;
		}
	}
	g_dbg_offset = offset;
	g_dbg_correct = correct;

	cnt_left  = Encoder_ReadClear(left);
	cnt_right = Encoder_ReadClear(right);
	g_actual_left  = cnt_left;
	g_actual_right = cnt_right;
	g_odo += (uint32_t)(((cnt_left < 0 ? -cnt_left : cnt_left) + (cnt_right < 0 ? -cnt_right : cnt_right)) / 2);	//累计里程

	pwm_left  = PID_Calc(&g_pid_left, (float)target_left, (float)cnt_left, CONTROL_PERIOD);
	pwm_right = PID_Calc(&g_pid_right,(float)target_right,(float)cnt_right,CONTROL_PERIOD);

	Motor_SetPWM((int16_t)pwm_left,(int16_t)pwm_right);
}

//控制环运行开关:1=运行,0=暂停
void Control_SetRun(uint8_t enable)
{
	s_ctrl_run = enable;
	if(enable == 0) s_ctrl_div = 0;
}

//1ms中断入口:10分频执行Control_Task
void Control_1msTick(void)
{
	if(s_ctrl_run == 0) return;
	s_ctrl_div++;
	if(s_ctrl_div < 10) return;
	s_ctrl_div = 0;
	Control_Task();
}

/* ---------------- 接口 ---------------- */
//设左右轮目标速度,单位脉冲/10ms
void Control_SetTarget(int16_t left,int16_t right)
{
	g_target_left = left;
	g_target_right = right;
}

//设目标航向角,微分基准对齐新目标防切段冲击
void Control_SetAngle(float target)
{
	target_angle_target = target;
	last_bias = target - Control_GetYaw();
}

//弧线段角度环强制使能
void Control_SetAngleEnable(uint8_t enable)
{
	angle_enable_flag = enable;
}

//原地转模式开关:1=一停一进,0=正常差速
void Control_SetPivot(uint8_t enable)
{
	if(enable == s_pivot) return;
	s_pivot = enable;
	PID_Init(&g_pid_left, g_param.vel_kp,g_param.vel_ki,g_param.vel_kd,0.0f,999.0f);
	PID_Init(&g_pid_right,g_param.vel_kp,g_param.vel_ki,g_param.vel_kd,0.0f,999.0f);
	last_bias = 0.0f;
}

//停车:清PID/目标/计数并刹车
void Control_Stop(void)
{
	PID_Init(&g_pid_left, g_param.vel_kp,g_param.vel_ki,g_param.vel_kd,0.0f,999.0f);
	PID_Init(&g_pid_right,g_param.vel_kp,g_param.vel_ki,g_param.vel_kd,0.0f,999.0f);
	s_pivot = 0;
	angle_enable_flag = 0;
	g_target_left = 0;
	g_target_right = 0;
	Line_Reset();
	(void)Encoder_ReadClear(left);
	(void)Encoder_ReadClear(right);
	Motor_SetPWM(0,0);
}

//清编码器计数
void Control_FlushEncoder(void)
{
	(void)Encoder_ReadClear(left);
	(void)Encoder_ReadClear(right);
}

//以当前Yaw为0度,清角度环微分基准
void Control_SetYawZero(void)
{
	Imu_YawSync();
	yaw_zero = s_yaw_last;
	last_bias = 0.0f;
}

//读相对航向角,单位度,范围(-90,270]
float Control_GetYaw(void)
{
	float y = Imu_Yaw() - yaw_zero;
	if(y < -90.0f) y += 360.0f;
	if(y > 270.0f) y -= 360.0f;
	return y;
}

/* ---------------- 参数读写 ---------------- */
//上电从EEPROM加载5个float,标志无效则用默认值
void Param_Load(void)
{
	uint8_t flag;
	if(AT24C02_ReadOneByte(PARAM_ADDR,&flag) != HAL_OK) return;
	if(flag != PARAM_FLAG) return;
	AT24C02_ReadByte(PARAM_ADDR+1,(uint8_t *)&g_param,sizeof(Param_t));
	PID_SetParameter(&g_pid_left, g_param.vel_kp,g_param.vel_ki,g_param.vel_kd);
	PID_SetParameter(&g_pid_right,g_param.vel_kp,g_param.vel_ki,g_param.vel_kd);
}

//参数存入EEPROM
void Param_Save(void)
{
	uint8_t flag = PARAM_FLAG;
	AT24C02_WriteOneByte(PARAM_ADDR,flag);
	HAL_Delay(5);
	AT24C02_WriteLongData(PARAM_ADDR+1,(uint8_t *)&g_param,sizeof(Param_t));
}

//字符串转float,支持正负/整数/小数
static float Param_ParseFloat(const char *s)
{
	float v = 0.0f,scale = 0.1f;
	uint8_t neg = 0,dot = 0;

	if(*s == '-'){ neg = 1; s++; }
	else if(*s == '+') s++;
	while(*s)
	{
		if(*s == '.')
		{
			if(dot) break;
			dot = 1;
		}
		else if(*s >= '0' && *s <= '9')
		{
			if(dot == 0) v = v*10.0f + (float)(*s - '0');
			else { v += (float)(*s - '0')*scale; scale *= 0.1f; }
		}
		else break;
		s++;
	}
	return (neg != 0) ? -v : v;
}

//解析"A_KP/A_KD/S_KP/S_KI/S_KD=数值",成功改参数并存EEPROM,返回1
uint8_t Control_ParseParam(char *line)
{
	char name[8],*eq;
	uint8_t i;
	float v;

	eq = strchr(line,'=');
	if(eq==0) return 0;
	i = 0;
	while(line+i<eq && i<7){ name[i]=line[i]; i++; }
	name[i] = '\0';
	v = Param_ParseFloat(eq+1);

	if(strcmp(name,"A_KP")==0) g_param.angle_kp = v;
	else if(strcmp(name,"A_KD")==0) g_param.angle_kd = v;
	else if(strcmp(name,"S_KP")==0) g_param.vel_kp = v;
	else if(strcmp(name,"S_KI")==0) g_param.vel_ki = v;
	else if(strcmp(name,"S_KD")==0) g_param.vel_kd = v;
	else return 0;

	PID_SetParameter(&g_pid_left, g_param.vel_kp,g_param.vel_ki,g_param.vel_kd);
	PID_SetParameter(&g_pid_right,g_param.vel_kp,g_param.vel_ki,g_param.vel_kd);
	Param_Save();
	return 1;
}

/* ---------------- 调试读取 ---------------- */
int16_t Control_GetTargetLeft(void)
{
	return g_target_left;
}

int16_t Control_GetTargetRight(void)
{
	return g_target_right;
}

int16_t Control_GetActualLeft(void)
{
	return g_actual_left;
}

int16_t Control_GetActualRight(void)
{
	return g_actual_right;
}

float Control_GetAngleTarget(void)
{
	return target_angle_target;
}

int16_t Control_GetOffset(void)
{
	return g_dbg_offset;
}

int16_t Control_GetCorrect(void)
{
	return g_dbg_correct;
}

uint32_t Control_GetOdo(void)
{
	return g_odo;
}

void Control_ResetOdo(void)
{
	g_odo = 0;
}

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
#include "task.h"
#include "eeprom.h"
#include <string.h>

#define ANGLE_LIMIT     10
//==== 角度环PD调参入口:改下面两个宏,重新编译烧录,不用串口 ====
//Kp为负(右转为正),绝对值越大回正越强,过大来回摆
//Kp=-1.0增强回正力;Kd=-20防角速度饱和成开关式阻尼(原-100满幅顿挫)
#define ANG_KP	(-1.0f)
#define ANG_KD	(-20.0f)
//===============================================================

//==== 速度环参数入口:改下面三个宏,重新编译烧录 ====
//原Ki=2按3m标定反推起步时间常数约2s,加速段拖尾;Ki=20缩短到约0.5s
#define VEL_KP	(5.0f)
#define VEL_KI	(20.0f)
#define VEL_KD	(0.0f)

//单轴航向模块(5字节短帧0xBB)直接输出航向角Yaw,不再取Roll
//右转应为正:若实测右转时Yaw变小,把IMU_YAW_SIGN改成-1.0f反号
#define IMU_YAW_SIGN	1.0f
//IMU突变保护:单次采样跳变超过"最小阈值+每ms允许转角*间隔"判为模块复位/异常,
//保持上次有效Yaw(冻结角度环),防Yaw突然归0导致角度环满舵大拐
#define YAW_JUMP_MIN	20.0f	//单次最小判突变量,单位度
#define YAW_JUMP_RATE	0.4f	//每ms允许的正常转角,0.4度/ms=400度/s
static uint8_t s_yaw_valid = 0;		//1=已有上次有效Yaw
static float s_yaw_last = 0.0f;		//上次有效Yaw(带符号)
static uint32_t s_yaw_tick = 0;		//上次采样时刻ms
static float Imu_YawRaw(void)
{
	return IMU_YAW_SIGN * Yaw();
}
//过滤器基准对齐当前原始Yaw:上电首次/重新校零发车时调用
static void Imu_YawSync(void)
{
	s_yaw_last = Imu_YawRaw();
	s_yaw_tick = HAL_GetTick();
	s_yaw_valid = 1;
}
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
	if(d > 180.0f) d -= 360.0f;	//跨±180取最短角差
	if(d < -180.0f) d += 360.0f;
	limit = YAW_JUMP_MIN + YAW_JUMP_RATE * (float)dt;
	if(d > limit || d < -limit)
	{
		return s_yaw_last;	//突变:不采纳,保持上次有效值
	}
	s_yaw_last = raw;
	return raw;
}

//角度环参数:PD值取上面的宏ANG_KP/ANG_KD,EEPROM旧参数作废
//速度环默认参数:见上方VEL_KP/VEL_KI/VEL_KD
Param_t g_param = {ANG_KP,ANG_KD,VEL_KP,VEL_KI,VEL_KD};
static const uint16_t PARAM_ADDR = 0;	//EEPROM存储起始地址


//左右轮PID实例
static PID g_pid_left;
static PID g_pid_right;
//11路传感器采样数据
static Sensor_Data g_sensor;

static float target_angle_target = 0.0f;  //目标航向,单位度
static float yaw_zero = 0.0f;             //航向零位,发车瞬间采样
static float last_bias = 0.0f;   		  //上次误差,算微分用
static uint8_t s_pivot = 0;             //1=原地转模式:基准0,靠角度环offset一停一进

//目标速度,单位:每10ms编码器脉冲数
static int16_t g_target_left = 0;
static int16_t g_target_right = 0;
static int16_t g_actual_left = 0;
static int16_t g_actual_right = 0;
static int16_t g_dbg_offset = 0;	//最近一拍角度环差速,调试显示offset
static int16_t g_dbg_correct = 0;	//最近一拍循迹修正,调试显示correct
static uint32_t s_pulse_left = 0;	//累计脉冲(定标用),在10ms中断内累加
static uint32_t s_pulse_right = 0;


//角度环:输出左右轮差速量,单位脉冲/10ms
static int16_t Angle_GetOffset(void)
{
	float bias,rate,out;

	bias = target_angle_target - Control_GetYaw();	//角度误差(相对零位)
	rate = bias - last_bias;                  //微分项,不做解缠/±180折回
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
	//增量式PID参数,速度环默认:VEL_KP/VEL_KI/VEL_KD
	//输出下限0只前进(禁止负速度/反转),上限999
	PID_Init(&g_pid_left,VEL_KP,VEL_KI,VEL_KD,0.0f,999.0f);
	PID_Init(&g_pid_right,VEL_KP,VEL_KI,VEL_KD,0.0f,999.0f);
	Param_Load();		//上电加载EEPROM里调好的参数

	//启动两路PWM输出,TIM4_CH3=PB8左轮,TIM4_CH4=PB9右轮
	HAL_TIM_PWM_Start(&htim4,TIM_CHANNEL_3);
	HAL_TIM_PWM_Start(&htim4,TIM_CHANNEL_4);

	//启动两路编码器计数
	Encoder_Init();

	//OLED初始化后直接进入菜单,由菜单负责刷屏
	OLED_Init();
	Menu_Init();
	Line_Reset();
}

//10ms周期任务:读编码器->PID->写电机
//10ms周期任务:读传感器->算循迹修正->读编码器->PID->写电机
void Control_Task(void)
{
	int16_t cnt_left,cnt_right;
	int16_t correct,offset;
	int16_t target_left,target_right;
	float pwm_left,pwm_right;
	//控制环固定10ms由SysTick分频调用(见Control_1msTick),不再需要dt守护
	//待机保护:Task给(0,0)时不叠加角度/循迹偏移,直接停机清PID/计数
	//否则IDLE那1s里残留目标角+旧零位会算出差速,单轮偷转/退出子菜单像"一次释放"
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
	//直段(奇):不用循迹;弧线段(偶):循迹纠正
	if((flag_times % 2) != 0)
	{
		Line_Reset();		//清循迹积分,防止进弧线时带着直段历史值跳变
		correct = 0;
	}
	else
	{
		correct = Line_GetCorrection(&g_sensor);
	}

	//角度环:直段(奇)保持/校准预设角,原地转也用它;弧线段(偶)关闭
	if((flag_times % 2) != 0) offset = Angle_GetOffset();
	else offset = 0;

	if(s_pivot == 0)
	{
		//差速叠加:左减右加(角度),左加右减(循迹)
		target_left  = g_target_left  - offset + correct;
		target_right = g_target_right + offset - correct;
	}
	else
	{
		//原地转:一侧前进,另一侧目标为负被PID下限0钳成停止(不反转)
		target_left  = -offset;
		target_right =  offset;
	}
	g_dbg_offset = offset;		//调试显示:角度环差速
	g_dbg_correct = correct;	//调试显示:循迹修正

	cnt_left  = Encoder_ReadClear(left);
	cnt_right = Encoder_ReadClear(right);
	g_actual_left  = cnt_left;
	g_actual_right = cnt_right;	//存本周期实测速度供VOFA读
	s_pulse_left  += (uint32_t)(cnt_left  < 0 ? -cnt_left  : cnt_left);
	s_pulse_right += (uint32_t)(cnt_right < 0 ? -cnt_right : cnt_right);

	pwm_left  = PID_Calc(&g_pid_left, (float)target_left, (float)cnt_left, CONTROL_PERIOD);
	pwm_right = PID_Calc(&g_pid_right,(float)target_right,(float)cnt_right,CONTROL_PERIOD);

	Motor_SetPWM((int16_t)pwm_left,(int16_t)pwm_right);
}

//控制环运行开关:1=主菜单允许SysTick分频执行控制,0=子菜单暂停
static uint8_t s_ctrl_run = 0;
static uint8_t s_ctrl_div = 0;

void Control_SetRun(uint8_t enable)
{
	s_ctrl_run = enable;
	if(enable == 0) s_ctrl_div = 0;		//暂停后归零,恢复第一拍仍是完整10ms
}

//1ms中断入口:SysTick调用,每10次进一拍Control_Task(10ms中断控环)
//控制环脱离主循环,OLED/串口阻塞不再拉长控制拍或丢拍
void Control_1msTick(void)
{
	if(s_ctrl_run == 0) return;
	s_ctrl_div++;
	if(s_ctrl_div < 10) return;
	s_ctrl_div = 0;
	Control_Task();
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

//原地转模式开关:1=一停一进原地转(基准0,只靠角度环offset),0=正常差速
void Control_SetPivot(uint8_t enable)
{
	if(enable == s_pivot) return;
	s_pivot = enable;
	PID_Init(&g_pid_left, g_param.vel_kp,g_param.vel_ki,g_param.vel_kd,0.0f,999.0f);
	PID_Init(&g_pid_right,g_param.vel_kp,g_param.vel_ki,g_param.vel_kd,0.0f,999.0f);
	last_bias = 0.0f;
}

//停车/暂停:清速度环PID状态、清编码器残留计数并刹车
void Control_Stop(void)
{
	PID_Init(&g_pid_left, g_param.vel_kp,g_param.vel_ki,g_param.vel_kd,0.0f,999.0f);
	PID_Init(&g_pid_right,g_param.vel_kp,g_param.vel_ki,g_param.vel_kd,0.0f,999.0f);
	s_pivot = 0;
	g_target_left = 0;
	g_target_right = 0;
	Line_Reset();
	(void)Encoder_ReadClear(left);		//丢掉暂停期间残留的计数
	(void)Encoder_ReadClear(right);
	Motor_SetPWM(0,0);
}

//暂停期间清编码器计数:每拍调用,防手拨车轮/惯性残余累积或16位溢出
void Control_FlushEncoder(void)
{
	(void)Encoder_ReadClear(left);
	(void)Encoder_ReadClear(right);
}

//航向取零:把当前Yaw记为零位,并清角度环微分基准
void Control_SetYawZero(void)
{
	Imu_YawSync();			//重新校零:过滤器基准对齐当前原始Yaw,解除冻结
	yaw_zero = s_yaw_last;
	last_bias = 0.0f;
}

//读相对航向:当前Yaw减零位,回绕到(-135,225]度
float Control_GetYaw(void)
{
	float y = Imu_Yaw() - yaw_zero;
	if(y < -135.0f) y += 360.0f;
	if(y > 225.0f) y -= 360.0f;
	return y;
}

//上电加载:从EEPROM读5个float,首字节非PARAM_FLAG则用默认值
//放在Control_Init()里,PID_Init之后调用
void Param_Load(void)
{
	uint8_t flag;
	if(AT24C02_ReadOneByte(PARAM_ADDR,&flag) != HAL_OK) return;
	if(flag != PARAM_FLAG) return;	//空片或无效,保留默认值
	AT24C02_ReadByte(PARAM_ADDR+1,(uint8_t *)&g_param,sizeof(Param_t));
	//把读回的速度参数推进两个PID实例
	PID_SetParameter(&g_pid_left, g_param.vel_kp,g_param.vel_ki,g_param.vel_kd);
	PID_SetParameter(&g_pid_right,g_param.vel_kp,g_param.vel_ki,g_param.vel_kd);
}

//保存到EEPROM:先写有效标志,再连续写5个float
void Param_Save(void)
{
	uint8_t flag = PARAM_FLAG;
	AT24C02_WriteOneByte(PARAM_ADDR,flag);
	HAL_Delay(5);
	AT24C02_WriteLongData(PARAM_ADDR+1,(uint8_t *)&g_param,sizeof(Param_t));
}

//字符串转float:支持正负号/整数/小数(替代atof,不链入浮点scanf库省Flash)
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
			if(dot) break;		//第二个小数点结束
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
	v = Param_ParseFloat(eq+1);

	if(strcmp(name,"A_KP")==0) g_param.angle_kp = v;
	else if(strcmp(name,"A_KD")==0) g_param.angle_kd = v;
	else if(strcmp(name,"S_KP")==0) g_param.vel_kp = v;
	else if(strcmp(name,"S_KI")==0) g_param.vel_ki = v;
	else if(strcmp(name,"S_KD")==0) g_param.vel_kd = v;
	else return 0;

	//速度参数改了要同步进两个PID实例才生效
	PID_SetParameter(&g_pid_left, g_param.vel_kp,g_param.vel_ki,g_param.vel_kd);
	PID_SetParameter(&g_pid_right,g_param.vel_kp,g_param.vel_ki,g_param.vel_kd);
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

//调试用:读最近一拍角度环差速(负=左快右慢,正=右快左慢)
int16_t Control_GetOffset(void)
{
	return g_dbg_offset;
}
//调试用:读最近一拍循迹修正
int16_t Control_GetCorrect(void)
{
	return g_dbg_correct;
}

//定标用:清累计脉冲
void Control_ResetPulse(void)
{
	s_pulse_left = 0;
	s_pulse_right = 0;
}

//定标用:读累计脉冲(左/右轮)
void Control_GetPulse(uint32_t *l,uint32_t *r)
{
	*l = s_pulse_left;
	*r = s_pulse_right;
}

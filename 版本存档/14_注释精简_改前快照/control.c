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
#define ANGLE_OUTPUT_LIMIT					12				//角度环输出限幅,单位脉冲/10ms(原10,随速度+25%取整)
#define PIVOT_SPEED							25				//原地转单轮目标速度,脉冲/10ms(原20,整体提速25%)
#define ANGLE_PROPORTIONAL_GAIN				(-1.25f)		//角度环比例(原-1.0,随速度+25%)
#define ANGLE_DERIVATIVE_GAIN				(-25.0f)		//角度环微分(原-20,随速度+25%)

#define VELOCITY_PROPORTIONAL_GAIN			(5.0f)			//速度环比例
#define VELOCITY_INTEGRAL_GAIN				(20.0f)			//速度环积分
#define VELOCITY_DERIVATIVE_GAIN			(0.0f)			//速度环微分

#define IMU_YAW_DIRECTION					1.0f			//右转为正,方向不符取-1.0f
#define YAW_JUMP_MINIMUM					20.0f			//Yaw跳变判定最小阈值,单位度
#define YAW_JUMP_RATE						0.4f			//每ms允许转角,度/ms

/* ---------------- 变量 ---------------- */
Param_t g_parameters = {ANGLE_PROPORTIONAL_GAIN,
						ANGLE_DERIVATIVE_GAIN,
						VELOCITY_PROPORTIONAL_GAIN,
						VELOCITY_INTEGRAL_GAIN,
						VELOCITY_DERIVATIVE_GAIN};			//当前参数

static const uint16_t PARAM_ADDRESS = 0;					//EEPROM存储起始地址

static PID left_wheel_pid;									//左轮PID
static PID right_wheel_pid;									//右轮PID
static Sensor_Data sensor_sample;							//灰度采样

static float target_heading_angle = 0.0f;					//目标航向角,单位度
static float yaw_zero_offset = 0.0f;						//航向零位
static float previous_angle_error = 0.0f;					//上次角度误差
static uint8_t pivot_mode_enabled = 0;						//1=原地转模式
static uint8_t angle_loop_enabled = 0;						//1=弧线段角度环使能

static int16_t left_target_speed = 0;						//左轮目标速度,脉冲/10ms
static int16_t right_target_speed = 0;						//右轮目标速度,脉冲/10ms
static int16_t left_actual_speed = 0;						//左轮实测速度,脉冲/10ms
static int16_t right_actual_speed = 0;						//右轮实测速度,脉冲/10ms
static int16_t debug_angle_offset = 0;						//角度环差速,调试用
static int16_t debug_line_correction = 0;					//循迹修正,调试用
static uint32_t odometer_pulses = 0;						//直段定长里程,左右平均脉冲累计

static uint8_t yaw_filter_valid = 0;						//1=已有有效Yaw
static float yaw_filter_last = 0.0f;						//上次有效Yaw
static uint32_t yaw_filter_last_tick = 0;					//上次采样时刻,ms

static uint8_t control_loop_running = 0;					//控制环运行开关
static uint8_t control_loop_divider = 0;					//1ms分频计数

/* ---------------- 航向滤波 ---------------- */
//原始Yaw带符号
static float Imu_YawRaw(void)
{
	return IMU_YAW_DIRECTION * Yaw();
}

//过滤器基准对齐当前原始Yaw
static void Imu_YawSync(void)
{
	yaw_filter_last = Imu_YawRaw();
	yaw_filter_last_tick = HAL_GetTick();
	yaw_filter_valid = 1;
}

//抑制Yaw跳变,超限时保持上次值
static float Imu_Yaw(void)
{
	float raw_yaw,yaw_delta,jump_limit;
	uint32_t current_tick,elapsed_time;

	if(yaw_filter_valid == 0)
	{
		Imu_YawSync();
		return yaw_filter_last;
	}
	raw_yaw = Imu_YawRaw();
	current_tick = HAL_GetTick();
	elapsed_time = current_tick - yaw_filter_last_tick;
	yaw_filter_last_tick = current_tick;
	yaw_delta = raw_yaw - yaw_filter_last;
	if(yaw_delta > 180.0f) yaw_delta -= 360.0f;
	if(yaw_delta < -180.0f) yaw_delta += 360.0f;
	jump_limit = YAW_JUMP_MINIMUM + YAW_JUMP_RATE * (float)elapsed_time;
	if(yaw_delta > jump_limit || yaw_delta < -jump_limit)
	{
		return yaw_filter_last;
	}
	yaw_filter_last = raw_yaw;
	return raw_yaw;
}

/* ---------------- 角度环 ---------------- */
//输出左右轮差速量,单位脉冲/10ms
static int16_t Angle_GetOffset(void)
{
	float angle_error,error_rate,angle_output;

	angle_error = target_heading_angle - Control_GetYaw();
	error_rate = angle_error - previous_angle_error;
	previous_angle_error = angle_error;

	angle_output = g_parameters.angle_proportional_gain*angle_error + g_parameters.angle_derivative_gain*error_rate;
	if(angle_output > ANGLE_OUTPUT_LIMIT) angle_output = ANGLE_OUTPUT_LIMIT;
	if(angle_output < -ANGLE_OUTPUT_LIMIT) angle_output = -ANGLE_OUTPUT_LIMIT;
	return (int16_t)angle_output;
}

/* ---------------- 初始化与控制拍 ---------------- */
//初始化按键/PID/EEPROM/PWM/编码器/OLED/菜单
void Control_Init(void)
{
	Key_Init();
	PID_Init(&left_wheel_pid,VELOCITY_PROPORTIONAL_GAIN,VELOCITY_INTEGRAL_GAIN,VELOCITY_DERIVATIVE_GAIN,0.0f,999.0f);		//下限0,不反转
	PID_Init(&right_wheel_pid,VELOCITY_PROPORTIONAL_GAIN,VELOCITY_INTEGRAL_GAIN,VELOCITY_DERIVATIVE_GAIN,0.0f,999.0f);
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
	int16_t left_pulse_count,right_pulse_count;
	int16_t line_correction,angle_offset;
	int16_t left_wheel_target,right_wheel_target;
	float left_pulse_output,right_pulse_output;

	//待机保护:目标为0且非原地转时直接停机并清状态
	if(pivot_mode_enabled == 0 && left_target_speed == 0 && right_target_speed == 0)
	{
		left_actual_speed  = Encoder_ReadClear(left);
		right_actual_speed = Encoder_ReadClear(right);
		PID_Init(&left_wheel_pid, g_parameters.velocity_proportional_gain,g_parameters.velocity_integral_gain,g_parameters.velocity_derivative_gain,0.0f,999.0f);
		PID_Init(&right_wheel_pid,g_parameters.velocity_proportional_gain,g_parameters.velocity_integral_gain,g_parameters.velocity_derivative_gain,0.0f,999.0f);
		Line_Reset();
		debug_angle_offset = 0;
		debug_line_correction = 0;
		Motor_SetPWM(0,0);
		return;
	}

	Sensor_Read(&sensor_sample);
	//两段都循迹,直段白地修正归0(弧段丢线保持)
	line_correction = Line_GetCorrection(&sensor_sample);
	if(((crossing_count % 2) != 0) && sensor_sample.line_present == 0) line_correction = 0;

	//角度环:直段(奇)常开,弧段(偶)由angle_loop_enabled按Yaw门限控制
	if(((crossing_count % 2) != 0) || angle_loop_enabled == 1) angle_offset = Angle_GetOffset();
	else angle_offset = 0;

	if(pivot_mode_enabled == 0)
	{
		left_wheel_target  = left_target_speed  - angle_offset + line_correction;
		right_wheel_target = right_target_speed + angle_offset - line_correction;
	}
	else
	{
		//原地转:向目标角方向单轮前进,另一轮停(不反转)
		if(target_heading_angle > Control_GetYaw())
		{
			left_wheel_target  = PIVOT_SPEED;
			right_wheel_target = 0;
		}
		else
		{
			left_wheel_target  = 0;
			right_wheel_target = PIVOT_SPEED;
		}
	}
	debug_angle_offset = angle_offset;
	debug_line_correction = line_correction;

	left_pulse_count  = Encoder_ReadClear(left);
	right_pulse_count = Encoder_ReadClear(right);
	left_actual_speed  = left_pulse_count;
	right_actual_speed = right_pulse_count;
	//ai提供补丁
	odometer_pulses += (uint32_t)(((left_pulse_count < 0 ? -left_pulse_count : left_pulse_count) + (right_pulse_count < 0 ? -right_pulse_count : right_pulse_count)) / 2);	//累计里程

	left_pulse_output  = PID_Calc(&left_wheel_pid, (float)left_wheel_target, (float)left_pulse_count, CONTROL_PERIOD);
	right_pulse_output = PID_Calc(&right_wheel_pid,(float)right_wheel_target,(float)right_pulse_count,CONTROL_PERIOD);

	Motor_SetPWM((int16_t)left_pulse_output,(int16_t)right_pulse_output);
}

//控制环运行开关:1=运行,0=暂停
void Control_SetRun(uint8_t enable)
{
	control_loop_running = enable;
	if(enable == 0) control_loop_divider = 0;
}

//1ms中断入口:10分频执行Control_Task
void Control_1msTick(void)
{
	if(control_loop_running == 0) return;
	control_loop_divider++;
	if(control_loop_divider < 10) return;
	control_loop_divider = 0;
	Control_Task();
}

/* ---------------- 接口 ---------------- */
//ai提供补丁
//设左右轮目标速度,单位脉冲/10ms
void Control_SetTarget(int16_t left,int16_t right)
{
	left_target_speed = left;
	right_target_speed = right;
}

//设目标航向角,微分基准对齐新目标防切段冲击
void Control_SetAngle(float target)
{
	target_heading_angle = target;
	previous_angle_error = target - Control_GetYaw();
}

//弧线段角度环强制使能
void Control_SetAngleEnable(uint8_t enable)
{
	angle_loop_enabled = enable;
}

//原地转模式开关:1=一停一进,0=正常差速
void Control_SetPivot(uint8_t enable)
{
	if(enable == pivot_mode_enabled) return;
	pivot_mode_enabled = enable;
	PID_Init(&left_wheel_pid, g_parameters.velocity_proportional_gain,g_parameters.velocity_integral_gain,g_parameters.velocity_derivative_gain,0.0f,999.0f);
	PID_Init(&right_wheel_pid,g_parameters.velocity_proportional_gain,g_parameters.velocity_integral_gain,g_parameters.velocity_derivative_gain,0.0f,999.0f);
	previous_angle_error = 0.0f;
}

//停车:清PID/目标/计数并刹车
void Control_Stop(void)
{
	PID_Init(&left_wheel_pid, g_parameters.velocity_proportional_gain,g_parameters.velocity_integral_gain,g_parameters.velocity_derivative_gain,0.0f,999.0f);
	PID_Init(&right_wheel_pid,g_parameters.velocity_proportional_gain,g_parameters.velocity_integral_gain,g_parameters.velocity_derivative_gain,0.0f,999.0f);
	pivot_mode_enabled = 0;
	angle_loop_enabled = 0;
	left_target_speed = 0;
	right_target_speed = 0;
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
	yaw_zero_offset = yaw_filter_last;
	previous_angle_error = 0.0f;
}

//读相对航向角,单位度,范围(-90,270]
float Control_GetYaw(void)
{
	float relative_yaw = Imu_Yaw() - yaw_zero_offset;
	if(relative_yaw < -90.0f) relative_yaw += 360.0f;
	if(relative_yaw > 270.0f) relative_yaw -= 360.0f;
	return relative_yaw;
}

/* ---------------- 参数读写 ---------------- */
//上电从EEPROM加载5个float,标志无效则用默认值
void Param_Load(void)
{
	uint8_t flag_byte;
	if(AT24C02_ReadOneByte(PARAM_ADDRESS,&flag_byte) != HAL_OK) return;
	if(flag_byte != PARAM_FLAG) return;
	AT24C02_ReadByte(PARAM_ADDRESS+1,(uint8_t *)&g_parameters,sizeof(Param_t));
	PID_SetParameter(&left_wheel_pid, g_parameters.velocity_proportional_gain,g_parameters.velocity_integral_gain,g_parameters.velocity_derivative_gain);
	PID_SetParameter(&right_wheel_pid,g_parameters.velocity_proportional_gain,g_parameters.velocity_integral_gain,g_parameters.velocity_derivative_gain);
}

//参数存入EEPROM
void Param_Save(void)
{
	uint8_t flag_byte = PARAM_FLAG;
	AT24C02_WriteOneByte(PARAM_ADDRESS,flag_byte);
	HAL_Delay(5);
	AT24C02_WriteLongData(PARAM_ADDRESS+1,(uint8_t *)&g_parameters,sizeof(Param_t));
}

//字符串转float,支持正负/整数/小数
static float Param_ParseFloat(const char *text)
{
	float value = 0.0f,scale_factor = 0.1f;
	uint8_t negative_flag = 0,decimal_flag = 0;

	if(*text == '-'){ negative_flag = 1; text++; }
	else if(*text == '+') text++;
	while(*text)
	{
		if(*text == '.')
		{
			if(decimal_flag) break;
			decimal_flag = 1;
		}
		else if(*text >= '0' && *text <= '9')
		{
			if(decimal_flag == 0) value = value*10.0f + (float)(*text - '0');
			else { value += (float)(*text - '0')*scale_factor; scale_factor *= 0.1f; }
		}
		else break;
		text++;
	}
	return (negative_flag != 0) ? -value : value;
}

//解析"A_KP/A_KD/S_KP/S_KI/S_KD=数值",成功改参数并存EEPROM,返回1
uint8_t Control_ParseParam(char *command_line)
{
	char parameter_name[8],*equals_sign;
	uint8_t index;
	float value;

	equals_sign = strchr(command_line,'=');
	if(equals_sign==0) return 0;
	index = 0;
	while(command_line+index<equals_sign && index<7){ parameter_name[index]=command_line[index]; index++; }
	parameter_name[index] = '\0';
	value = Param_ParseFloat(equals_sign+1);

	if(strcmp(parameter_name,"A_KP")==0) g_parameters.angle_proportional_gain = value;
	else if(strcmp(parameter_name,"A_KD")==0) g_parameters.angle_derivative_gain = value;
	else if(strcmp(parameter_name,"S_KP")==0) g_parameters.velocity_proportional_gain = value;
	else if(strcmp(parameter_name,"S_KI")==0) g_parameters.velocity_integral_gain = value;
	else if(strcmp(parameter_name,"S_KD")==0) g_parameters.velocity_derivative_gain = value;
	else return 0;

	PID_SetParameter(&left_wheel_pid, g_parameters.velocity_proportional_gain,g_parameters.velocity_integral_gain,g_parameters.velocity_derivative_gain);
	PID_SetParameter(&right_wheel_pid,g_parameters.velocity_proportional_gain,g_parameters.velocity_integral_gain,g_parameters.velocity_derivative_gain);
	Param_Save();
	return 1;
}

/* ---------------- 调试读取 ---------------- */
int16_t Control_GetTargetLeft(void)
{
	return left_target_speed;
}

int16_t Control_GetTargetRight(void)
{
	return right_target_speed;
}

int16_t Control_GetActualLeft(void)
{
	return left_actual_speed;
}

int16_t Control_GetActualRight(void)
{
	return right_actual_speed;
}

float Control_GetAngleTarget(void)
{
	return target_heading_angle;
}

int16_t Control_GetOffset(void)
{
	return debug_angle_offset;
}

int16_t Control_GetCorrect(void)
{
	return debug_line_correction;
}

uint32_t Control_GetOdo(void)
{
	return odometer_pulses;
}

void Control_ResetOdo(void)
{
	odometer_pulses = 0;
}

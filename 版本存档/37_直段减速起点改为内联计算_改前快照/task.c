//控制层:任务状态机,上电自动发车,按crossing_count编排分段
//crossing_count奇=直段(角度环常开,目标A/C);偶=弧段(按Yaw门限开角度环,到位后本段锁死);全程循迹
#include "task.h"
#include "control.h"
#include "sensor.h"
#include "line.h"

/* ---------------- 宏定义 ---------------- */
#define TASK_SPEED						90				//正常速度,脉冲/10ms
#define TASK_ANGLE_TOLERANCE			2.0f			//直段原地转到位容差,度
#define TASK_STRAIGHT_PULSES			6500			//直段定长兜底,左右平均脉冲累计(A→C实测)
#define TASK_STRAIGHT_DECEL_START		(TASK_STRAIGHT_PULSES * 3 / 4)	//直段减速起点,最后25%才开始降速
#define TASK_PRESS_MINIMUM_ODOMETER		2000			//压线提前的最小里程,防转完还压着弧尾线
#define TASK_STRAIGHT_END_SPEED			20				//直段末端速度,脉冲/10ms
#define TASK_ARC_CONFIRM_LINE_STEPS		30				//弧段至少确认压线拍数,够数才允许判出弧
#define TASK_ARC_TURN_ANGLE				180.0f			//弧段出弧所需相对入弧转角,度
#define TASK_ARC_TURN_TOLERANCE			3.0f			//弧段转角到位容差,度

#define TASK_ANGLE_POINT_A				43.000000f		//直段目标角 atan(80/80),R=40,补偿2度
#define TASK_ANGLE_POINT_C				137.000000f		//180-A
#define TASK_ANGLE_POINT_B				(-54.520000f)	//弧段调整角,入口按1.5度补偿
#define TASK_ANGLE_POINT_D				231.510000f		//180+A,入口按1.5度补偿

/* ---------------- 变量 ---------------- */
uint16_t crossing_count;								//过线次数
static uint8_t previous_line_state;						//上一拍压线状态
static uint8_t release_count;							//弧段全白连续拍数
static uint8_t arc_line_steps;							//弧段已确认压线的拍数
static uint8_t arc_completed;							//弧段角度环已到位锁存,防Yaw折返后重开
static float arc_entry_yaw;								//入弧首次压线时的yaw副本
static uint8_t arc_entry_valid;							//已记录入弧yaw副本
static uint8_t arc_turn_completed;						//弧段相对入弧转角已到位锁存
static uint8_t rotation_completed;						//直段原地转已到位
static uint16_t previous_flag;							//上一拍段号,用于换段清锁存
static Sensor_Data active_sensor;						//本拍灰度
static TaskState_t active_state;						//当前状态
static uint32_t start_time_milliseconds;				//上电计时起点
static float segment_target_angle;						//当前已下发目标角

/* ---------------- 内部函数 ---------------- */
//目标角有变化才下发,避免每拍清角度微分基准
static void Angle_SetOnce(float target_angle)
{
	if(target_angle != segment_target_angle)
	{
		segment_target_angle = target_angle;
		Control_SetAngle(target_angle);
	}
}

//弧段出弧:进弧首次压线记录入弧yaw副本,压够拍数且相对转角到177度且角度到位后全白1拍确认出弧
static void Mode_Update(const Sensor_Data *sensor_data)
{
	if(previous_line_state == 0)
	{
		if(sensor_data->active_count >= 1)		//进弧后首次扫到线,确认已在弧线上
		{
			previous_line_state = 1;
			arc_line_steps = 1;
			arc_entry_yaw = Control_GetYaw();	//记录入弧yaw副本,不改IMU角度本身
			arc_entry_valid = 1;
			arc_turn_completed = 0;
		}
	}
	else
	{
		if(arc_entry_valid && arc_turn_completed == 0)	//用副本算相对转角,到177度立即锁存
		{
			float turn_delta = Control_GetYaw() - arc_entry_yaw;
			if(turn_delta > 180.0f) turn_delta -= 360.0f;
			if(turn_delta < -180.0f) turn_delta += 360.0f;
			if(turn_delta < 0.0f) turn_delta = -turn_delta;
			if(turn_delta >= TASK_ARC_TURN_ANGLE - TASK_ARC_TURN_TOLERANCE)
			{
				arc_turn_completed = 1;
			}
		}
		if(sensor_data->active_count == 0)		//离线:全白1拍确认出弧
		{
			if(arc_line_steps >= TASK_ARC_CONFIRM_LINE_STEPS && arc_completed && arc_turn_completed)	//压够拍数且角度到位且转够180度才承认出弧
			{
				release_count++;
				if(release_count >= 1)
				{
					crossing_count++;
					previous_line_state = 0;
					rotation_completed = 0;
					release_count = 0;
					arc_line_steps = 0;
				}
			}
		}
		else
		{
			release_count = 0;
			if(arc_line_steps < 255) arc_line_steps++;
		}
	}
}

/* ---------------- 任务 ---------------- */
void Task_Init(void)
{
	active_state = TASK_IDLE;
	start_time_milliseconds = HAL_GetTick();
	crossing_count = 1;
	previous_line_state = 0;
	release_count = 0;
	arc_line_steps = 0;
	arc_completed = 0;
	arc_entry_yaw = 0.0f;
	arc_entry_valid = 0;
	arc_turn_completed = 0;
	rotation_completed = 0;
	previous_flag = 0;
	segment_target_angle = 0.0f;
}

//10ms周期调度
void Task_Task(void)
{
	float current_yaw;
	int16_t segment_speed;

	Sensor_Read(&active_sensor);

	if(active_state == TASK_IDLE)
	{
		if(HAL_GetTick() - start_time_milliseconds >= 1000)
		{
			Control_SetYawZero();
			Control_SetPivot(0);
			Control_SetAngleEnable(0);
			active_state = TASK_RUN;
		}
		Control_SetTarget(0,0);
		return;
	}
	if(active_state == TASK_DONE)
	{
		Control_Stop();
		return;
	}

	//弧段:确认压线后全白1拍出弧;直段:压线提前进弧,走满定长兜底
	if((crossing_count % 2) == 0)
	{
		Mode_Update(&active_sensor);
	}
	else if(rotation_completed == 1)
	{
		uint32_t odometer_value = Control_GetOdo();
		if(odometer_value >= TASK_STRAIGHT_PULSES || (odometer_value >= TASK_PRESS_MINIMUM_ODOMETER && active_sensor.active_count >= 1))
		{
			crossing_count++;
			previous_line_state = 0;
			release_count = 0;
			rotation_completed = 0;
		}
	}

	if(crossing_count != previous_flag)	//换段清弧段锁存与循迹历史
	{
		previous_flag = crossing_count;
		arc_completed = 0;
		arc_entry_valid = 0;
		arc_turn_completed = 0;
		Line_Reset();
	}

	//分段表:crossing_count%4选目标角,弧段按Yaw门限决定角度环开关
	//此处为ai提供思路
		switch(crossing_count % 4)
	{
		case 1:
		case 3:
		{
			float target_angle = ((crossing_count % 4) == 1) ? TASK_ANGLE_POINT_A : TASK_ANGLE_POINT_C;
			Angle_SetOnce(target_angle);
			if(rotation_completed == 0)
			{
				current_yaw = Control_GetYaw() - target_angle;
				if(current_yaw < 0.0f) current_yaw = -current_yaw;
				if(current_yaw <= TASK_ANGLE_TOLERANCE)
				{
					rotation_completed = 1;
					Control_SetPivot(0);
					Control_ResetOdo();
					Line_Reset();
					previous_line_state = 0;			//转完从白地状态重新计数
					release_count = 0;
				}
				else
				{
					Control_SetPivot(1);
				}
			}
			break;
		}
		case 2:
			current_yaw = Control_GetYaw();
			if(arc_completed == 0 && current_yaw > TASK_ANGLE_POINT_B)
			{
				Angle_SetOnce(TASK_ANGLE_POINT_B);
				Control_SetAngleEnable(1);
			}
			else
			{
				arc_completed = 1;	//已到B或已锁存,本段不再开
				Control_SetAngleEnable(0);
			}
			break;
		default:	//crossing_count%4==0
			current_yaw = Control_GetYaw();
			if(arc_completed == 0 && current_yaw < TASK_ANGLE_POINT_D)
			{
				Angle_SetOnce(TASK_ANGLE_POINT_D);
				Control_SetAngleEnable(1);
			}
			else
			{
				arc_completed = 1;	//已到D或已锁存,本段不再开
				Control_SetAngleEnable(0);
			}
			break;
	}
	//直段转到位后:前75%保持TASK_SPEED,最后25%从TASK_SPEED线性降到END
	//此处为ai提供思路
	if(((crossing_count % 2) != 0) && rotation_completed == 1)
	{
		uint32_t odometer_value = Control_GetOdo();
		if(odometer_value <= TASK_STRAIGHT_DECEL_START)
		{
			segment_speed = TASK_SPEED;		//前75%不减速
		}
		else
		{
			if(odometer_value > TASK_STRAIGHT_PULSES) odometer_value = TASK_STRAIGHT_PULSES;
			segment_speed = TASK_SPEED - (int16_t)((uint32_t)(TASK_SPEED - TASK_STRAIGHT_END_SPEED) * (odometer_value - TASK_STRAIGHT_DECEL_START) / (TASK_STRAIGHT_PULSES - TASK_STRAIGHT_DECEL_START));
		}
		Control_SetTarget(segment_speed, segment_speed);
	}
	else
	{
		Control_SetTarget(TASK_SPEED, TASK_SPEED);
	}
}

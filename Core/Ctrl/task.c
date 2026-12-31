//控制层:任务状态机,上电自动发车,按crossing_count编排分段
//crossing_count奇=直段(角度环常开,目标A/C);偶=弧段(按Yaw门限开角度环,到位后本段锁死);全程循迹
#include "task.h"
#include "control.h"
#include "sensor.h"
#include "line.h"
#include "config.h"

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
static float distance_last_error;						//上次距离误差
static uint8_t distance_loop_valid;						//1=本段距离环已初始化
static uint8_t start_forward_flag;						//上电前进标志位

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
static int16_t Distance_calc(uint32_t odo)
{
	float error, delta_error, output;

	error = (float)TASK_STRAIGHT_PULSES - (float)odo;
	if(error < 0.0f) error = 0.0f;
	if(error <= (float)(TASK_STRAIGHT_PULSES * 5 / 100)) return -70;	//最后3%:直接反速度急停

	if(distance_loop_valid == 0)			//新直段第一拍:记录基准误差
	{
		distance_last_error = error;
		distance_loop_valid = 1;
	}

	delta_error = error - distance_last_error;	//本拍误差变化量
	distance_last_error = error;				//留给下一拍

	output = TASK_STRAIGHT_END_SPEED + 
			TASK_DISTANCE_KP * error + 
			TASK_DISTANCE_KD * delta_error / CONTROL_PERIOD;	//基准速度+P+D
	if(output > TASK_SPEED) output = TASK_SPEED;		//远距离限到最高速度
	if(output < TASK_STRAIGHT_END_SPEED) output = TASK_STRAIGHT_END_SPEED;
	return (int16_t)output;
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
	distance_last_error = 0.0f;
	distance_loop_valid = 0;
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
	//前进10cm只执行一次
	if(start_forward_flag == 0)
	{
		Control_SetTarget(TASK_SPEED, TASK_SPEED);
		if(Control_GetOdo() >= TASK_START_FORWARD_PULSES) start_forward_flag = 1;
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
		distance_loop_valid = 0;			//换段复位距离环状态
		arc_completed = 0;
		arc_entry_valid = 0;
		arc_turn_completed = 0;
		Line_Reset();
	}

	if(crossing_count > TASK_LAP_COUNT * 4)	//每圈4段,跑满4圈停车
	{
		active_state = TASK_DONE;
		Control_Stop();
		return;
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
	//直段转到位后:距离环按里程给速度,越接近定长越慢
	//此处为ai提供思路
	if(((crossing_count % 2) != 0) && rotation_completed == 1)
	{
		uint32_t odometer_value = Control_GetOdo();
		if(odometer_value > TASK_STRAIGHT_PULSES) odometer_value = TASK_STRAIGHT_PULSES;
		segment_speed = Distance_calc(odometer_value);
		Control_SetTarget(segment_speed, segment_speed);
	}
	else
	{
		Control_SetTarget(TASK_SPEED, TASK_SPEED);
	}

}

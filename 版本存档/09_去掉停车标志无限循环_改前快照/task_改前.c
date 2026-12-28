//控制层:任务状态机,上电自动发车,按分段流程按flag_times编排分段
//flag奇=直段(角度环常开,目标A/C);flag偶=弧段(按Yaw门限开角度环,到位后本段锁死);全程循迹
#include "task.h"
#include "control.h"
#include "sensor.h"
#include "line.h"

/* ---------------- 宏定义 ---------------- */
#define TASK_SPEED			35		//正常速度,脉冲/10ms(恒定30)
#define TASK_FINISH_FLAGS	34		//4圈完成:flag到17停车(对齐分段表)
#define TASK_ANGLE_TOL		2.0f	//直段原地转到位容差,度
#define TASK_STRAIGHT_PULSES	8000	//直段定长兜底,左右平均脉冲累计(A→C实测)
#define TASK_PRESS_MIN_ODO	2000	//压线提前的最小里程,防转完还压着弧尾线
#define TASK_STRAIGHT_END_SPEED	15	//直段末端降到的速度,脉冲/10ms

#define TASK_ANGLE_A		38.659808f	//直段目标角 atan(80/100),按R=40标准
#define TASK_ANGLE_C		141.340192f	//180-A
#define TASK_ANGLE_B		(-38.659808f)	//弧段调整角
#define TASK_ANGLE_D		218.659808f	//180+A

/* ---------------- 变量 ---------------- */
uint16_t flag_times;		//过线次数
static uint8_t last_line;	//上一拍压线状态
static uint8_t release_cnt;	//弧段全白连续拍数
static uint8_t arc_done;	//弧段角度环已到位锁存,防Yaw折返后重开
static uint8_t rot_done;	//直段原地转已到位
static uint16_t last_flag;	//上一拍段号,用于换段清锁存
static Sensor_Data act_sensor;	//本拍灰度
static TaskState_t act_state;	//当前状态
static uint32_t start_ms;	//上电计时起点
static float seg_target;	//当前已下发目标角

/* ---------------- 内部函数 ---------------- */
//目标角有变化才下发,避免每拍清角度微分基准
static void Angle_SetOnce(float target)
{
	if(target != seg_target)
	{
		seg_target = target;
		Control_SetAngle(target);
	}
}

//弧段出弧:进弧后确认压线在线上,之后全白连续2拍确认出弧
static void Mode_Update(const Sensor_Data *d)
{
	if(last_line == 0)
	{
		if(d->count >= 1)		//进弧后首次压线,确认已在弧线上
		{
			last_line = 1;
		}
	}
	else
	{
		if(d->count == 0)		//离线:全白连续2拍才算
		{
			release_cnt++;
			if(release_cnt >= 3)
			{
				flag_times++;
				last_line = 0;
				rot_done = 0;
				release_cnt = 0;
			}
		}
		else
		{
			release_cnt = 0;
		}
	}
}

/* ---------------- 任务 ---------------- */
void Task_Init(void)
{
	act_state = TASK_IDLE;
	start_ms = HAL_GetTick();
	flag_times = 1;
	last_line = 0;
	release_cnt = 0;
	arc_done = 0;
	rot_done = 0;
	last_flag = 0;
	seg_target = 0.0f;
}

//10ms周期调度
void Task_Task(void)
{
	float yaw;
	int16_t spd;

	Sensor_Read(&act_sensor);

	if(act_state == TASK_IDLE)
	{
		if(HAL_GetTick() - start_ms >= 1000)
		{
			Control_SetYawZero();
			Control_SetPivot(0);
			Control_SetAngleEnable(0);
			act_state = TASK_RUN;
		}
		Control_SetTarget(0,0);
		return;
	}
	if(act_state == TASK_DONE)
	{
		Control_Stop();
		return;
	}

	//弧段:确认压线后全白2拍出弧;直段:压线提前进弧,走满定长兜底
	if((flag_times % 2) == 0)
	{
		Mode_Update(&act_sensor);
	}
	else if(rot_done == 1)
	{
		uint32_t odo = Control_GetOdo();
		if(odo >= TASK_STRAIGHT_PULSES || (odo >= TASK_PRESS_MIN_ODO && act_sensor.count >= 1))
		{
			flag_times++;
			last_line = 0;
			release_cnt = 0;
			rot_done = 0;
		}
	}

	if(flag_times != last_flag)	//换段清弧段锁存与循迹历史
	{
		last_flag = flag_times;
		arc_done = 0;
		Line_Reset();
	}

	if(flag_times >= TASK_FINISH_FLAGS)
	{
		Control_Stop();
		act_state = TASK_DONE;
		return;
	}

	//分段表:flag%4选目标角,弧段按Yaw门限决定角度环开关
	switch(flag_times % 4)
	{
		case 1:
		case 3:
		{
			float target = ((flag_times % 4) == 1) ? TASK_ANGLE_A : TASK_ANGLE_C;
			Angle_SetOnce(target);
			if(rot_done == 0)
			{
				yaw = Control_GetYaw() - target;
				if(yaw < 0.0f) yaw = -yaw;
				if(yaw <= TASK_ANGLE_TOL)
				{
					rot_done = 1;
					Control_SetPivot(0);
					Control_ResetOdo();
					Line_Reset();
					last_line = 0;			//转完从白地状态重新计数
					release_cnt = 0;
				}
				else
				{
					Control_SetPivot(1);
				}
			}
			break;
		}
		case 2:
			yaw = Control_GetYaw();
			if(arc_done == 0 && yaw > TASK_ANGLE_B)
			{
				Angle_SetOnce(TASK_ANGLE_B);
				Control_SetAngleEnable(1);
			}
			else
			{
				arc_done = 1;	//已到B或已锁存,本段不再开
				Control_SetAngleEnable(0);
			}
			break;
		default:	//flag%4==0
			yaw = Control_GetYaw();
			if(arc_done == 0 && yaw < TASK_ANGLE_D)
			{
				Angle_SetOnce(TASK_ANGLE_D);
				Control_SetAngleEnable(1);
			}
			else
			{
				arc_done = 1;	//已到D或已锁存,本段不再开
				Control_SetAngleEnable(0);
			}
			break;
	}
	//直段转到位后:按已走里程占定长的比例把速度从 TASK_SPEED 线性降到 END
	if(((flag_times % 2) != 0) && rot_done == 1)
	{
		uint32_t odo = Control_GetOdo();
		if(odo > TASK_STRAIGHT_PULSES) odo = TASK_STRAIGHT_PULSES;
		spd = TASK_SPEED - (int16_t)((uint32_t)(TASK_SPEED - TASK_STRAIGHT_END_SPEED) * odo / TASK_STRAIGHT_PULSES);
		Control_SetTarget(spd, spd);
	}
	else
	{
		Control_SetTarget(TASK_SPEED, TASK_SPEED);
	}
}

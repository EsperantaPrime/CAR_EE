//控制层:任务状态机,上电自动发车,按分段流程按flag_times编排分段
//flag奇=直段(角度环常开,目标A/C);flag偶=弧段(按Yaw门限开角度环,到位后本段锁死);全程循迹
#include "task.h"
#include "control.h"
#include "sensor.h"

/* ---------------- 宏定义 ---------------- */
#define TASK_SPEED			30		//正常速度,脉冲/10ms(恒定30)
#define TASK_FINISH_FLAGS	17		//4圈完成:flag到17停车(对齐分段表)

#define TASK_ANGLE_A		35.234834f	//直段目标角 atan(76/100)-2
#define TASK_ANGLE_C		144.765166f	//180-A
#define TASK_ANGLE_B		(-35.234834f)	//弧段调整角
#define TASK_ANGLE_D		215.234834f	//180+A

/* ---------------- 变量 ---------------- */
uint16_t flag_times;		//过线次数
static uint8_t last_line;	//上一拍压线状态
static uint8_t sync_stage;	//起点线对齐:0=等起点线,1=已压起点线等离开,2=正常计数
static uint8_t release_cnt;	//起点线离开/弧段全白连续拍数
static uint8_t arc_done;	//弧段角度环已到位锁存,防Yaw折返后重开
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

//发车对齐:压线等离开,没压等首次压到线,都不计数
static void Mode_Sync(const Sensor_Data *d)
{
	uint8_t pressed = (d->count >= 1) ? 1 : 0;

	last_line = pressed;
	release_cnt = 0;
	sync_stage = (pressed != 0) ? 1 : 0;
}

//段切换:压线(>=1路,)单拍确认进弧,离线(全白连续2拍)确认出弧
static void Mode_Update(const Sensor_Data *d)
{
	if(sync_stage == 0)
	{
		if(d->count >= 1)
		{
			sync_stage = 1;
			last_line = 1;
			release_cnt = 0;
		}
		return;
	}
	if(sync_stage == 1)
	{
		if(d->count == 0)
		{
			release_cnt++;
			if(release_cnt >= 3)
			{
				sync_stage = 2;
				last_line = 0;
				release_cnt = 0;
			}
		}
		else
		{
			release_cnt = 0;
		}
		return;
	}

	if(last_line == 0)
	{
		if(d->count >= 1)		//压线:1路即算()
		{
			flag_times++;
			last_line = 1;
			release_cnt = 0;
		}
	}
	else
	{
		if(d->count == 0)		//离线:全白连续2拍才算
		{
			release_cnt++;
			if(release_cnt >= 2)
			{
				flag_times++;
				last_line = 0;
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
	sync_stage = 0;
	release_cnt = 0;
	arc_done = 0;
	last_flag = 0;
	seg_target = 0.0f;
}

//10ms周期调度
void Task_Task(void)
{
	float yaw;

	Sensor_Read(&act_sensor);

	if(act_state == TASK_IDLE)
	{
		if(HAL_GetTick() - start_ms >= 1000)
		{
			Control_SetYawZero();
			Control_SetPivot(0);
			Control_SetAngleEnable(0);
			Mode_Sync(&act_sensor);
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

	Mode_Update(&act_sensor);

	if(flag_times != last_flag)	//换段清弧段锁存
	{
		last_flag = flag_times;
		arc_done = 0;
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
			Angle_SetOnce(TASK_ANGLE_A);
			break;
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
		case 3:
			Angle_SetOnce(TASK_ANGLE_C);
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
	Control_SetTarget(TASK_SPEED,TASK_SPEED);
}

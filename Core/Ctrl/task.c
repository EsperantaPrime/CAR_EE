//控制层:任务状态机,全程循迹,上电自动发车
#include "task.h"
#include "control.h"
#include "sensor.h"

/* ---------------- 宏定义 ---------------- */
#define TASK_SPEED			30		//运行速度,脉冲/10ms
#define TASK_SYNC_WINDOW	5000	//起点线判定窗口,脉冲

#define TASK_ANGLE_A		35.234834f	//直段目标角 atan(76/100)-2
#define TASK_ANGLE_C		144.765166f	//180-A
#define TASK_ANGLE_B		(-35.234834f)	//弧线段调整角
#define TASK_ANGLE_D		215.234834f	//180+A

/* ---------------- 变量 ---------------- */
uint16_t flag_times;		//过线次数
static uint8_t last_line;	//上一拍压线状态
static uint8_t sync_stage;	//0=等起点线,1=已压起点线,2=正常计数
static uint8_t release_cnt;	//离开线连续拍数
static uint32_t seg_pulses;	//本段累计脉冲(左右平均)
static uint32_t start_ms;	//上电计时起点
static TaskState_t act_state;	//当前状态
static Sensor_Data act_sensor;	//本拍灰度
static uint16_t last_seg;	//上次段号
static uint8_t adjust_done;	//调整段角度已到位

/* ---------------- 内部函数 ---------------- */
//当前直段预设角:flag%4==1/3取A/C
static float Seg_Angle(void)
{
	return ((flag_times % 4) == 1) ? TASK_ANGLE_A : TASK_ANGLE_C;
}

//发车对齐:压线等离开,没压等首次压到线,均不计数
static void Mode_Sync(const Sensor_Data *d)
{
	uint8_t pressed = (d->count >= 1) ? 1 : 0;

	last_line = pressed;
	release_cnt = 0;
	seg_pulses = 0;
	sync_stage = (pressed != 0) ? 1 : 0;
}

//过线检测:压线>=2路=压线(1拍),全0=离开(2拍)
//压线->flag_times++进弧,离开线->flag_times++出弧
static void Mode_Update(const Sensor_Data *d)
{
	uint8_t pressed,released;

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
				seg_pulses = 0;
			}
		}
		else
		{
			release_cnt = 0;
		}
		return;
	}

	pressed = (d->count >= 2) ? 1 : 0;
	released = (d->count == 0) ? 1 : 0;

	if(pressed && last_line == 0)
	{
		flag_times++;
		last_line = 1;
		release_cnt = 0;
	}
	else if(released && last_line == 1)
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

/* ---------------- 任务 ---------------- */
void Task_Init(void)
{
	act_state = TASK_IDLE;
	start_ms = HAL_GetTick();
	flag_times = 1;
	last_line = 0;
	sync_stage = 0;
	release_cnt = 0;
	seg_pulses = 0;
	last_seg = 0;
	adjust_done = 0;
}

//10ms周期调度
void Task_Task(void)
{
	int16_t al,ar;
	float yaw;

	Sensor_Read(&act_sensor);

	if(act_state == TASK_IDLE)
	{
		if(HAL_GetTick() - start_ms >= 1000)
		{
			Control_SetYawZero();
			Mode_Sync(&act_sensor);
			flag_times = 1;
			last_seg = 1;
			adjust_done = 0;
			Control_SetAngleEnable(0);
			Control_SetAngle(TASK_ANGLE_A);
			Control_SetTarget(TASK_SPEED,TASK_SPEED);
			act_state = TASK_RUN;
		}
		else
		{
			Control_SetTarget(0,0);
		}
		return;
	}

	//本拍里程累计:上一拍左右实测脉冲取平均
	al = Control_GetActualLeft();
	ar = Control_GetActualRight();
	if(al < 0) al = -al;
	if(ar < 0) ar = -ar;
	seg_pulses += (uint32_t)((al + ar) / 2);

	//对齐窗口内没压到线,视为无起点线,直接正常计数
	if(sync_stage == 0 && seg_pulses >= TASK_SYNC_WINDOW)
	{
		sync_stage = 2;
		last_line = 0;
		release_cnt = 0;
	}

	Mode_Update(&act_sensor);

	//进新段首拍:设目标角,偶段复位调整锁存
	if(flag_times != last_seg)
	{
		last_seg = flag_times;
		seg_pulses = 0;
		adjust_done = 0;
		if((flag_times % 2) == 1)
		{
			Control_SetAngle(Seg_Angle());
			Control_SetAngleEnable(0);
		}
		else if((flag_times % 4) == 2)
		{
			Control_SetAngle(TASK_ANGLE_B);
		}
		else
		{
			Control_SetAngle(TASK_ANGLE_D);
		}
	}

	//偶段调整段:未到位开角度环,到位后本段锁定关闭
	if((flag_times % 2) == 0)
	{
		if((flag_times % 4) == 2)
		{
			yaw = Control_GetYaw();
			if(yaw <= TASK_ANGLE_B) adjust_done = 1;
		}
		else
		{
			yaw = Control_GetYaw();
			if(yaw >= TASK_ANGLE_D) adjust_done = 1;
		}
		Control_SetAngleEnable(adjust_done == 0 ? 1 : 0);
	}

	Control_SetTarget(TASK_SPEED,TASK_SPEED);
}

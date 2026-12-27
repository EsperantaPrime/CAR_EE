//控制层:任务状态机,上电自动发车
//直段(flag奇):原地校准->定长直行->原地扫线;弧线段(flag偶):调整段角度环+循迹
#include "task.h"
#include "control.h"
#include "sensor.h"

/* ---------------- 宏定义 ---------------- */
#define TASK_SPEED			30		//正常速度,脉冲/10ms
#define TASK_RUN_PULSES		5295	//直段定长,左右平均脉冲累计值
#define TASK_SYNC_WINDOW	5000	//起点线判定窗口,脉冲

#define TASK_ANGLE_A		35.234834f	//直段预设角 atan(76/100)-2
#define TASK_ANGLE_C		144.765166f	//180-A
#define TASK_ANGLE_B		(-35.234834f)	//弧线段调整角
#define TASK_ANGLE_D		215.234834f	//180+A

#define TASK_ANGLE_TOL		2.0f	//原地校准到位容差,度
#define TASK_SWEEP_RANGE	20.0f	//扫线范围,预设角±20°

#define TASK_ENTER_SPEED	12		//入弧降速
#define TASK_ENTER_TICKS	20		//降速持续拍数

/* ---------------- 类型 ---------------- */
enum { SEG_ROTATE = 0, SEG_DRIVE, SEG_SWEEP };	//直段子步骤

/* ---------------- 变量 ---------------- */
uint16_t flag_times;		//过线次数
static uint8_t seg_step;	//直段子步骤
static uint8_t last_line;	//上一拍压线状态
static uint8_t sync_stage;	//0=等起点线,1=已压起点线,2=正常计数
static uint8_t release_cnt;	//离开线连续拍数
static uint8_t enter_cnt;	//入弧降速剩余拍数
static int8_t sweep_dir;	//扫线方向:1=正向,-1=反向
static uint32_t seg_pulses;	//本段累计脉冲(左右平均)
static uint32_t start_ms;	//上电计时起点
static TaskState_t act_state;	//当前状态
static Sensor_Data act_sensor;	//本拍灰度
static uint16_t last_seg;	//上次段号
static uint8_t adjust_done;	//调整段角度已到位

/* ---------------- 弧段定标 ---------------- */
uint32_t arc_cal_pl,arc_cal_pr;		//最近弧段左右累计脉冲
uint16_t arc_cal_ticks;				//最近弧段拍数
int16_t arc_cal_yaw_s,arc_cal_yaw_e;	//最近弧段进/出角,度x10
static uint32_t arc_pl,arc_pr;		//当前弧段累计脉冲
static uint16_t arc_ticks;			//当前弧段拍数
static float arc_yaw_s;				//进弧时航向角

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
	seg_step = SEG_DRIVE;
	last_line = 0;
	sync_stage = 0;
	release_cnt = 0;
	enter_cnt = 0;
	seg_pulses = 0;
	last_seg = 0;
	adjust_done = 0;
}

//10ms周期调度
void Task_Task(void)
{
	int16_t al,ar;
	float yaw,d;
	uint16_t flag;
	uint8_t new_seg;

	Sensor_Read(&act_sensor);

	if(act_state == TASK_IDLE)
	{
		if(HAL_GetTick() - start_ms >= 1000)
		{
			Control_SetYawZero();
			Mode_Sync(&act_sensor);
			flag_times = 1;
			last_seg = 1;
			seg_step = SEG_DRIVE;
			Control_SetPivot(0);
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

	//对齐窗口内没压到线,视为无起点线,直接正常计数
	if(sync_stage == 0 && seg_pulses >= TASK_SYNC_WINDOW)
	{
		sync_stage = 2;
		last_line = 0;
		release_cnt = 0;
	}

	//原地校准期间屏蔽过线计数,防转头扫过弧线误计flag
	if(!(((flag_times % 2) == 1) && seg_step == SEG_ROTATE))
	{
		Mode_Update(&act_sensor);
	}

	flag = flag_times;
	new_seg = (flag != last_seg) ? 1 : 0;

	//段号变化:锁存上一弧段定标;进新段首拍设角度与速度
	if(new_seg != 0)
	{
		if(last_seg >= 2 && (last_seg % 2) == 0)
		{
			arc_cal_pl = arc_pl;
			arc_cal_pr = arc_pr;
			arc_cal_ticks = arc_ticks;
			arc_cal_yaw_s = (int16_t)(arc_yaw_s * 10.0f);
			arc_cal_yaw_e = (int16_t)(Control_GetYaw() * 10.0f);
		}
		last_seg = flag;
		adjust_done = 0;
		seg_pulses = 0;
		if((flag % 2) == 1)
		{
			seg_step = SEG_ROTATE;
			enter_cnt = 0;
			Control_SetAngle(Seg_Angle());
			Control_SetAngleEnable(0);
			Control_SetPivot(1);
			Control_SetTarget(0,0);
		}
		else
		{
			if((flag % 4) == 2) Control_SetAngle(TASK_ANGLE_B);
			else Control_SetAngle(TASK_ANGLE_D);
			Control_SetPivot(0);
			enter_cnt = TASK_ENTER_TICKS;
			Control_SetTarget(TASK_ENTER_SPEED,TASK_ENTER_SPEED);
		}
	}

	//直段:校准 -> 定长直行 -> 扫线
	if((flag_times % 2) == 1)
	{
		switch(seg_step)
		{
			case SEG_ROTATE:		//原地转到预设角
				Control_SetPivot(1);
				Control_SetTarget(0,0);
				yaw = Control_GetYaw();
				d = yaw - Seg_Angle();
				if(d < 0) d = -d;
				if(d <= TASK_ANGLE_TOL)
				{
					Control_SetPivot(0);
					seg_pulses = 0;
					seg_step = SEG_DRIVE;
					Control_SetTarget(TASK_SPEED,TASK_SPEED);
					last_line = (act_sensor.count >= 2) ? 1 : 0;	//校准结束按当前灰度重对齐
					release_cnt = 0;
				}
				break;

			case SEG_DRIVE:			//保角直行,累计脉冲到定长
				al = Control_GetActualLeft();
				ar = Control_GetActualRight();
				if(al < 0) al = -al;
				if(ar < 0) ar = -ar;
				seg_pulses += (uint32_t)((al + ar) / 2);
				if(seg_pulses >= TASK_RUN_PULSES)
				{
					seg_step = SEG_SWEEP;
					sweep_dir = 1;
					Control_SetPivot(1);
					Control_SetTarget(0,0);
					Control_SetAngle(Seg_Angle() + TASK_SWEEP_RANGE * (float)sweep_dir);
				}
				else
				{
					Control_SetTarget(TASK_SPEED,TASK_SPEED);
				}
				break;

			case SEG_SWEEP:			//原地±20°扫线,压线由Mode_Update推进
				Control_SetPivot(1);
				Control_SetTarget(0,0);
				yaw = Control_GetYaw();
				d = Seg_Angle() + TASK_SWEEP_RANGE * (float)sweep_dir;
				if((sweep_dir > 0 && yaw >= d) || (sweep_dir < 0 && yaw <= d))
				{
					sweep_dir = (int8_t)(-sweep_dir);
					Control_SetAngle(Seg_Angle() + TASK_SWEEP_RANGE * (float)sweep_dir);
				}
				break;

			default:
				break;
		}
		return;
	}

	//弧段定标:进弧首拍清累计,之后每拍累加左右脉冲与拍数
	if(new_seg != 0)
	{
		arc_pl = 0;
		arc_pr = 0;
		arc_ticks = 0;
		arc_yaw_s = Control_GetYaw();
	}
	else
	{
		al = Control_GetActualLeft();
		ar = Control_GetActualRight();
		if(al < 0) al = -al;
		if(ar < 0) ar = -ar;
		arc_pl += (uint32_t)al;
		arc_pr += (uint32_t)ar;
		arc_ticks++;
	}

	//弧线段调整段:未到位开角度环,到位后锁定
	switch(flag_times % 4)
	{
		case 2:
			yaw = Control_GetYaw();
			if(yaw <= TASK_ANGLE_B) adjust_done = 1;
			Control_SetAngleEnable(adjust_done == 0 ? 1 : 0);
			break;
		case 0:
			yaw = Control_GetYaw();
			if(yaw >= TASK_ANGLE_D) adjust_done = 1;
			Control_SetAngleEnable(adjust_done == 0 ? 1 : 0);
			break;
		default:
			break;
	}

	//入弧降速倒计时,归零回正常速度
	if(enter_cnt > 0)
	{
		enter_cnt--;
		if(enter_cnt == 0) Control_SetTarget(TASK_SPEED,TASK_SPEED);
		else Control_SetTarget(TASK_ENTER_SPEED,TASK_ENTER_SPEED);
	}
	else
	{
		Control_SetTarget(TASK_SPEED,TASK_SPEED);
	}
}

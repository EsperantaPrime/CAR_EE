//控制层:任务状态机,上电自动发车
//过线判定沿用旧三圈方案:压线>=2路(1拍)进弧线段,离开线(全0连续2拍)出弧;起点线压/离不计数
//直段(flag奇):原地校准->定长直行->原地扫线,行进中压线或扫到线即进弧线段
//弧线段(flag偶):调整段角度环(A/B/C/D剧本)+循迹,到位锁存
#include "task.h"
#include "control.h"
#include "sensor.h"

//目标速度,单位:每10ms编码器脉冲数
#define TASK_SPEED	30

//直段定长:左右轮平均脉冲累加到该值后原地扫线(128cm预设8825的60% ≈ 77cm)
#define TASK_RUN_PULSES	5295

//起点线判定窗口:发车后走满该里程内压到的线才当起点线(不计过线);超出还没压到则视为无起点线
#define TASK_SYNC_WINDOW	5000

//直段预设角(相对发车朝向):A、C交替
#define TASK_ANGLE_A	35.37f
#define TASK_ANGLE_C	144.63f

//弧线段调整段目标角:出C点切线0度转35.37/出D点切线180度转35.37,到位后交给循迹
#define TASK_ANGLE_B	-35.37f
#define TASK_ANGLE_D	215.37f

//原地校准到位容差(度)
#define TASK_ANGLE_TOL	2.0f

//扫线范围:预设角左右各扫这么多度,到边界折返
#define TASK_SWEEP_RANGE	20.0f

//入弧降速:进弧先低速建立循迹修正,TASK_ENTER_TICKS拍(10ms/拍)后回TASK_SPEED
#define TASK_ENTER_SPEED	12
#define TASK_ENTER_TICKS	20

//直段子步骤
enum { SEG_ROTATE = 0, SEG_DRIVE, SEG_SWEEP };

uint16_t flag_times;		//过线次数,全局只读
static uint8_t seg_step;	//直段子步骤
static uint8_t last_line;	//上一拍是否在线上
static uint8_t sync_stage;	//起点对齐:0=等起点线,1=已压起点线等离开,2=正常过线计数
static uint8_t release_cnt;	//离开线连续拍数,2拍确认防抖动
static uint8_t enter_cnt;	//入弧降速剩余拍数
static int8_t sweep_dir;	//扫线方向:1=向预设角正方向,-1=负方向
static uint32_t seg_pulses;	//本段累计编码器脉冲(左右平均)
static uint32_t start_ms;	//上电计时基准
static TaskState_t act_state;	//当前任务状态
static Sensor_Data act_sensor;	//本拍采样
static uint16_t last_seg;	//上次过线计数,用于检测进新段
static uint8_t adjust_done;	//调整段角度已到位(锁存,防Yaw回绕后再次开环)

//当前直段预设角:flag%4==1/3 -> A/C
static float Seg_Angle(void)
{
	return ((flag_times % 4) == 1) ? TASK_ANGLE_A : TASK_ANGLE_C;
}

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

//发车对齐:发车已压起点线就等离开,没压就等首次压到起点线,两步都不计过线
static void Mode_Sync(const Sensor_Data *d)
{
	uint8_t pressed = (d->count >= 1) ? 1 : 0;

	last_line = pressed;
	release_cnt = 0;
	seg_pulses = 0;
	sync_stage = (pressed != 0) ? 1 : 0;
}

//过线检测:压线至少2路算压线(1拍确认),全0路算离开(2拍确认);起点线压/离都不计数
//压线->flag_times++(直段进弧线);离开线->flag_times++(弧线出弧转直段)
static void Mode_Update(const Sensor_Data *d)
{
	uint8_t pressed,released;

	if(sync_stage == 0)
	{
		//等起点线:首次压到线(>=1路)只作对齐,不计数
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
		//已压起点线:等离开(连续2拍全0),离开不计数
		if(d->count == 0)
		{
			release_cnt++;
			if(release_cnt >= 2)
			{
				sync_stage = 2;
				last_line = 0;
				release_cnt = 0;
				seg_pulses = 0;	//直道里程从起点线开始量
			}
		}
		else
		{
			release_cnt = 0;
		}
		return;
	}

	//正常过线计数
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

//10ms周期调度
void Task_Task(void)
{
	int16_t al,ar;
	float yaw,d;
	uint16_t flag;

	Sensor_Read(&act_sensor);

	if(act_state == TASK_IDLE)
	{
		if(HAL_GetTick() - start_ms >= 1000)
		{
			Control_SetYawZero();	//发车瞬间取当前朝向为0度
			Mode_Sync(&act_sensor);	//起点线对齐:压线等离开,没压等首次压到线,都不计过线
			flag_times = 1;
			last_seg = 1;			//首发段已初始化,不重复进新段
			seg_step = SEG_DRIVE;	//起步直接定长直行,角度环自己拉向预设角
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

	//等起点线阶段走满对齐窗口仍没压到线:视为场地无起点线,直接进入正常计数(里程不清零)
	if(sync_stage == 0 && seg_pulses >= TASK_SYNC_WINDOW)
	{
		sync_stage = 2;
		last_line = 0;
		release_cnt = 0;
	}

	Mode_Update(&act_sensor);	//过线计数:压线↑进弧线,离开线2拍出弧

	flag = flag_times;

	//进新段:只在新段首拍下角度/速度命令
	if(flag != last_seg)
	{
		last_seg = flag;
		adjust_done = 0;
		seg_pulses = 0;
		if((flag % 2) == 1)
		{
			seg_step = SEG_ROTATE;	//直段:先原地校准到预设角
			enter_cnt = 0;
			Control_SetAngle(Seg_Angle());
			Control_SetAngleEnable(0);
			Control_SetPivot(1);
			Control_SetTarget(0,0);
		}
		else
		{
			//弧线段:调整段目标角 + 循迹接手 + 入弧降速
			if((flag % 4) == 2) Control_SetAngle(TASK_ANGLE_B);
			else Control_SetAngle(TASK_ANGLE_D);
			Control_SetPivot(0);
			enter_cnt = TASK_ENTER_TICKS;
			Control_SetTarget(TASK_ENTER_SPEED,TASK_ENTER_SPEED);
		}
	}

	//直段(flag奇):原地校准 -> 定长直行 -> 原地扫线(行进中压线直接进弧线段)
	if((flag_times % 2) == 1)
	{
		switch(seg_step)
		{
			case SEG_ROTATE:		//一停一进原地转到预设角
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
				}
				break;

			case SEG_DRIVE:		//角度环保持预设角,定长直行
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

			case SEG_SWEEP:		//原地在预设角附近扫线,压到线由Mode_Update推进flag进弧线段
				Control_SetPivot(1);
				Control_SetTarget(0,0);
				yaw = Control_GetYaw();
				d = Seg_Angle() + TASK_SWEEP_RANGE * (float)sweep_dir;	//扫线边界
				if((sweep_dir > 0 && yaw >= d) || (sweep_dir < 0 && yaw <= d))
				{
					sweep_dir = (int8_t)(-sweep_dir);	//到边界折返
					Control_SetAngle(Seg_Angle() + TASK_SWEEP_RANGE * (float)sweep_dir);
				}
				break;

			default:
				break;
		}
		return;
	}

	//弧线段(flag偶):调整段每拍判断,没到位就开角度环,到位后本段锁死关闭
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

	//入弧降速阶段,倒计时结束回正常速度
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

//控制层:任务状态机,上电自动发车
//流程:直段(原地校准->定长直行->原地扫线)->扫到线进弧线循迹->丢线出弧,全程只前进
#include "task.h"
#include "control.h"
#include "sensor.h"

//目标速度,单位:每10ms编码器脉冲数
#define TASK_SPEED	30

//直段定长:左右轮平均脉冲累加到该值后原地扫线(128cm预设8825的60% ≈ 77cm)
#define TASK_RUN_PULSES	5295

//直段预设角(相对发车朝向):A、C交替
#define TASK_ANGLE_A	35.37f
#define TASK_ANGLE_C	144.63f

//原地校准到位容差(度)
#define TASK_ANGLE_TOL	2.0f

//扫线范围:预设角左右各扫这么多度,到边界折返
#define TASK_SWEEP_RANGE	20.0f

//入弧降速:扫线命中先低速建立循迹修正,TASK_ENTER_TICKS拍(10ms/拍)后回TASK_SPEED
#define TASK_ENTER_SPEED	12
#define TASK_ENTER_TICKS	20

//出弧判定:弧线段连续丢线拍数(10ms/拍)
#define TASK_LOST_CNT	10

//直段子步骤
enum { SEG_ROTATE = 0, SEG_DRIVE, SEG_SWEEP };

uint16_t flag_times;		//段计数:奇=直段 偶=弧线循迹
static uint8_t seg_step;	//直段子步骤
static uint8_t lost_cnt;	//弧线段连续丢线拍数
static uint8_t enter_cnt;	//入弧降速剩余拍数
static int8_t sweep_dir;	//扫线方向:1=向预设角正方向,-1=负方向
static uint32_t seg_pulses;	//本段累计编码器脉冲(左右平均)
static uint32_t start_ms;	//上电计时基准
static TaskState_t act_state;	//当前任务状态
static Sensor_Data act_sensor;	//本拍采样

//当前直段预设角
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
	lost_cnt = 0;
	enter_cnt = 0;
	seg_pulses = 0;
}

//10ms周期调度
void Task_Task(void)
{
	int16_t al,ar;
	float yaw,d;

	Sensor_Read(&act_sensor);

	if(act_state == TASK_IDLE)
	{
		if(HAL_GetTick() - start_ms >= 1000)
		{
			Control_SetYawZero();	//发车瞬间取当前朝向为0度
			flag_times = 1;
			seg_step = SEG_DRIVE;	//起步直接定长直行,角度环自己拉向预设角
			seg_pulses = 0;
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

	//弧线段(flag偶):循迹跟线,连续丢线TASK_LOST_CNT拍判定出弧
	if((flag_times % 2) == 0)
	{
		if(enter_cnt > 0)		//入弧降速阶段,倒计时结束回正常速度
		{
			enter_cnt--;
			if(enter_cnt == 0) Control_SetTarget(TASK_SPEED,TASK_SPEED);
		}
		if(act_sensor.present == 0) lost_cnt++;
		else lost_cnt = 0;
		if(lost_cnt >= TASK_LOST_CNT)
		{
			lost_cnt = 0;
			enter_cnt = 0;
			flag_times++;			//转直段
			seg_step = SEG_ROTATE;	//先原地校准到预设角
			seg_pulses = 0;
			Control_SetAngle(Seg_Angle());
			Control_SetPivot(1);
			Control_SetTarget(0,0);
		}
		return;
	}

	//直线段(flag奇):原地校准 -> 定长直行 -> 原地扫线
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

		case SEG_SWEEP:		//原地在预设角附近扫线,压到线直接进弧线循迹
			Control_SetPivot(1);
			Control_SetTarget(0,0);
			if(act_sensor.count >= 2)
			{
				Control_SetPivot(0);
				flag_times++;		//转弧线段,循迹接手
				lost_cnt = 0;
				enter_cnt = TASK_ENTER_TICKS;	//先降速给循迹修正建立时间
				Control_SetTarget(TASK_ENTER_SPEED,TASK_ENTER_SPEED);
				break;
			}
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
}

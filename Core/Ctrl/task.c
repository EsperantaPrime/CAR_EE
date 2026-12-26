//控制层:任务状态机,上电自动发车
//直段(flag奇):原地校准->定长直行->原地扫线,扫到线才flag++
//弧线段(flag偶):旧三圈流程 调整段角度环(A/B/C/D剧本)+循迹,离开线2拍flag++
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

//弧线段调整段目标角:出C点切线0度转35.37/出D点切线180度转35.37,到位后交给循迹
#define TASK_ANGLE_B	-35.37f
#define TASK_ANGLE_D	215.37f

//原地校准到位容差(度)
#define TASK_ANGLE_TOL	2.0f

//扫线范围:预设角左右各扫这么多度,到边界折返
#define TASK_SWEEP_RANGE	20.0f

//入弧降速:扫线命中先低速建立循迹修正,TASK_ENTER_TICKS拍(10ms/拍)后回TASK_SPEED
#define TASK_ENTER_SPEED	12
#define TASK_ENTER_TICKS	20

//出弧计数:弧线段离开线(全0)连续拍数
#define TASK_RELEASE_CNT	2

//直段子步骤
enum { SEG_ROTATE = 0, SEG_DRIVE, SEG_SWEEP };

uint16_t flag_times;		//段计数:奇=直段 偶=弧线段
static uint8_t seg_step;	//直段子步骤
static uint8_t release_cnt;	//离开线连续拍数(弧线段出弧计数)
static uint8_t enter_cnt;	//入弧降速剩余拍数
static int8_t sweep_dir;	//扫线方向:1=向预设角正方向,-1=负方向
static uint32_t seg_pulses;	//本段累计编码器脉冲(左右平均)
static uint32_t start_ms;	//上电计时基准
static TaskState_t act_state;	//当前任务状态
static Sensor_Data act_sensor;	//本拍采样
static uint16_t last_seg;	//上次段号,用于检测进新段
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
	release_cnt = 0;
	enter_cnt = 0;
	seg_pulses = 0;
	last_seg = 0;
	adjust_done = 0;
}

//弧线段离弧计数:离开线(全0)连续TASK_RELEASE_CNT拍 -> 出弧转下一段直段
static void Mode_Update(const Sensor_Data *d)
{
	if(d->count == 0)
	{
		release_cnt++;
		if(release_cnt >= TASK_RELEASE_CNT)
		{
			release_cnt = 0;
			flag_times++;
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
			flag_times = 1;
			last_seg = 1;			//首发段已初始化,不重复进新段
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

	flag = flag_times;

	//进新段:只在新段首拍下角度命令(直段原地校准角/弧段调整段目标角)
	if(flag != last_seg)
	{
		last_seg = flag;
		adjust_done = 0;
		seg_pulses = 0;
		if((flag % 2) == 1)
		{
			seg_step = SEG_ROTATE;	//直段:先原地校准到预设角
			enter_cnt = 0;			//离开弧线段,清入弧降速剩余拍数
			Control_SetAngle(Seg_Angle());
			Control_SetAngleEnable(0);
			Control_SetPivot(1);
			Control_SetTarget(0,0);
		}
		else if((flag % 4) == 2)
		{
			Control_SetAngle(TASK_ANGLE_B);	//调整段目标角
		}
		else
		{
			Control_SetAngle(TASK_ANGLE_D);	//调整段目标角
		}
	}

	//直段(flag奇):原地校准 -> 定长直行 -> 原地扫线,扫到线才flag++转弧线段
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

			case SEG_SWEEP:		//原地在预设角附近扫线,压到线才进弧线段
				Control_SetPivot(1);
				Control_SetTarget(0,0);
				if(act_sensor.count >= 2)
				{
					Control_SetPivot(0);
					flag_times++;		//扫线命中才转弧线段,循迹接手
					release_cnt = 0;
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

	Mode_Update(&act_sensor);	//离弧检测:离开线连续2拍 -> flag_times++ 转下一段直段
}

//控制层:任务状态机,上电自动发车,按分段流程逻辑按flag_times编排分段
//flag奇=直段(角度环常开,目标A/C);flag偶=弧段(按Yaw门限开关角度环,目标B/D);全程循迹
//段切换:kaka式里程闸门(走够本段70%才允许切)+直段见线进弧/弧段全白出弧;BasicCar式200ms冷却+弧段全白连续拍数确认
#include "task.h"
#include "control.h"
#include "sensor.h"

/* ---------------- 宏定义 ---------------- */
#define TASK_SPEED			30		//正常速度,脉冲/10ms
#define TASK_FINISH_FLAGS	17		//4圈完成:flag到17停车

#define TASK_ANGLE_A		35.234834f	//直段目标角 atan(76/100)-2
#define TASK_ANGLE_C		144.765166f	//180-A
#define TASK_ANGLE_B		(-35.234834f)	//弧段调整角
#define TASK_ANGLE_D		215.234834f	//180+A

#define TASK_LEN_STRAIGHT	8825	//直段长度,脉冲(128cm,6895脉冲/米)
#define TASK_LEN_ARC		8664	//弧段长度,脉冲(pi*40cm)
#define TASK_GATE_PCT		70		//里程闸门:走够本段70%才允许切换
#define TASK_EDGE_MS		200		//两次切换最小间隔,ms
#define TASK_LOSS_TICKS		10		//弧段全白连续拍数确认出弧,10拍=100ms

/* ---------------- 变量 ---------------- */
uint16_t flag_times;			//过线次数
static uint8_t sync_stage;		//起点线对齐:0=等起点线,1=已压起点线等离开,2=正常计数
static uint8_t release_cnt;		//连续全白拍数:对齐离开/弧段出弧
static uint32_t seg_pulses;		//本段累计脉冲(左右平均)
static uint32_t edge_ms;		//上次切换时刻,ms
static Sensor_Data act_sensor;	//本拍灰度
static TaskState_t act_state;	//当前状态
static uint32_t start_ms;		//上电计时起点
static float seg_target;		//当前已下发目标角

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

//里程闸门:走够本段70%且距上次切换>=200ms才允许切换
static uint8_t Gate_Ok(void)
{
	uint16_t len;

	len = ((flag_times % 2) != 0) ? TASK_LEN_STRAIGHT : TASK_LEN_ARC;
	if(seg_pulses < (uint32_t)len * TASK_GATE_PCT / 100) return 0;
	if(HAL_GetTick() - edge_ms < TASK_EDGE_MS) return 0;
	return 1;
}

//发车对齐:压线等离开,没压等首次压到线,都不计数
static void Mode_Sync(const Sensor_Data *d)
{
	sync_stage = (d->count >= 1) ? 1 : 0;
	release_cnt = 0;
}

//段切换:直段见线(闸门后)进弧,弧段全白连续10拍(闸门后)回直段
static void Mode_Update(const Sensor_Data *d)
{
	uint8_t now;

	if(sync_stage == 0)
	{
		if(d->count >= 1)
		{
			sync_stage = 1;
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
				release_cnt = 0;
				seg_pulses = 0;
				edge_ms = HAL_GetTick();
			}
		}
		else
		{
			release_cnt = 0;
		}
		return;
	}

	now = (d->count >= 1) ? 1 : 0;

	if((flag_times % 2) != 0)		//直段:只认见线
	{
		if(now != 0 && Gate_Ok())
		{
			flag_times++;
			seg_pulses = 0;
			edge_ms = HAL_GetTick();
			release_cnt = 0;
		}
	}
	else							//弧段:只认全白连续拍数
	{
		if(now == 0)
		{
			release_cnt++;
			if(release_cnt >= TASK_LOSS_TICKS && Gate_Ok())
			{
				flag_times++;
				seg_pulses = 0;
				edge_ms = HAL_GetTick();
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
	sync_stage = 0;
	release_cnt = 0;
	seg_pulses = 0;
	edge_ms = HAL_GetTick();
	seg_target = 0.0f;
}

//10ms周期调度
void Task_Task(void)
{
	float yaw;
	int16_t al,ar;

	Sensor_Read(&act_sensor);

	if(act_state == TASK_IDLE)
	{
		if(HAL_GetTick() - start_ms >= 1000)
		{
			Control_SetYawZero();
			Control_SetPivot(0);
			Control_SetAngleEnable(0);
			Mode_Sync(&act_sensor);
			seg_pulses = 0;
			edge_ms = HAL_GetTick();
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

	//本段里程累计,左右轮平均脉冲
	al = Control_GetActualLeft();
	ar = Control_GetActualRight();
	if(al < 0) al = -al;
	if(ar < 0) ar = -ar;
	seg_pulses += (uint32_t)((al + ar) / 2);

	Mode_Update(&act_sensor);

	if(flag_times >= TASK_FINISH_FLAGS)
	{
		Control_Stop();
		act_state = TASK_DONE;
		return;
	}

	//flag%4选目标角,弧段按Yaw门限决定角度环开关
	switch(flag_times % 4)
	{
		case 1:
			Angle_SetOnce(TASK_ANGLE_A);
			break;
		case 2:
			yaw = Control_GetYaw();
			if(yaw > TASK_ANGLE_B)
			{
				Angle_SetOnce(TASK_ANGLE_B);
				Control_SetAngleEnable(1);
			}
			else
			{
				Control_SetAngleEnable(0);
			}
			break;
		case 3:
			Angle_SetOnce(TASK_ANGLE_C);
			break;
		default:	//flag%4==0
			yaw = Control_GetYaw();
			if(yaw < TASK_ANGLE_D)
			{
				Angle_SetOnce(TASK_ANGLE_D);
				Control_SetAngleEnable(1);
			}
			else
			{
				Control_SetAngleEnable(0);
			}
			break;
	}
	Control_SetTarget(TASK_SPEED,TASK_SPEED);
}

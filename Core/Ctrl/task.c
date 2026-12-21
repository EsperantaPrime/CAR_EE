//控制层:任务状态机,上电自动发车,按flag_times编排分段角度剧本
#include "task.h"
#include "control.h"
#include "sensor.h"

//直线段目标速度,单位:每10ms编码器脉冲数(循迹调参基准30,速度定标后再修正)
#define TASK_SPEED_STRAIGHT	70
//弧线段目标速度,同上(暂与直道一致,速度定标后再修正)
#define TASK_SPEED_CURVE	30

#define TASK_ANGLE_A	40.0f		//余1直冲目标角
#define TASK_ANGLE_B	-30.0f		//余2调整目标角
#define TASK_ANGLE_C	140.0f		//余3直冲目标角
#define TASK_ANGLE_D	210.0f		//余0调整目标角,210度

//路段计数:全局供控制/显示/遥测读
uint16_t flag_times;		//过线次数,初值1=起点直线段
#if TASK_STRAIGHT_ONLY == 0
static uint8_t last_line;	//上次压线状态,用于边沿检测
static uint8_t chg_cnt;		//状态变化连续计数,用于消抖
static uint8_t ignore_edge;	//1=起点压线,离开起点线的首个边沿不算过线
static Sensor_Data act_sensor;	//本拍采样,只为取present喂路段计数
static uint16_t last_seg;		//上次过线计数,用于检测进新段
#endif

static TaskState_t act_state;		//当前任务状态
static uint32_t start_ms;		//上电计时基准

//路段计数初始化:起点在直线段
static void Mode_Init(void)
{
	flag_times = 1;
#if TASK_STRAIGHT_ONLY == 0
	last_line = 0;
	chg_cnt = 0;
	ignore_edge = 0;
#endif
}

#if TASK_STRAIGHT_ONLY == 0
//发车时同步基准:当前压线状态只作起点,不算一次过线
static void Mode_Sync(uint8_t present)
{
	last_line = present;
	chg_cnt = 0;
	ignore_edge = (present != 0) ? 1 : 0;	//起点压线:离开那一下不计
}

//边沿检测:压线状态连续2拍(20ms)与基准不同才计一次过线,防上电/噪声误触发
static void Mode_Update(uint8_t present)
{
	if(present != last_line)
	{
		chg_cnt++;
		if(chg_cnt >= 2)
		{
			if(ignore_edge)
			{
				ignore_edge = 0;	//忽略起点压线离开的首个边沿
			}
			else
			{
				flag_times++;
			}
			last_line = present;
			chg_cnt = 0;
		}
	}
	else
	{
		chg_cnt = 0;
	}
}
#endif

void Task_Init(void)
{
	act_state = TASK_IDLE;
	start_ms = HAL_GetTick();
#if TASK_STRAIGHT_ONLY == 0
	last_seg = 0;
#endif
	Mode_Init();
}


//10ms周期调度
void Task_Task(void)
{
#if TASK_STRAIGHT_ONLY == 1
	//只走直线:1s后取零位,目标0度,角度环常开,左右同速一直跑
	switch(act_state)
	{
		case TASK_IDLE:
			if(HAL_GetTick()-start_ms >= 1000)
			{
				Control_SetYawZero();		//发车瞬间取当前朝向为0度
				Control_SetAngle(0.0f);		//直线目标航向0度
				Control_SetAngleEnable(1);	//角度环常开
				act_state = TASK_RUN;
			}
			Control_SetTarget(0,0);
			break;

		case TASK_RUN:
			Control_SetTarget(TASK_SPEED_STRAIGHT,TASK_SPEED_STRAIGHT);
			break;

		default:
			break;
	}
#else
	int16_t left,right;
	uint16_t flag;
	float yaw;

	Sensor_Read(&act_sensor);

	switch(act_state)
	{
		case TASK_IDLE:
			//延时到就自动发车,这一拍仍给0速
			if(HAL_GetTick()-start_ms >= 1000)
			{
				Control_SetYawZero();	//发车瞬间取当前朝向为0度
				Mode_Sync(act_sensor.present);	//起点压线状态作基准,不算过线
				act_state = TASK_RUN;
			}
			Control_SetTarget(0,0);
			break;

		case TASK_RUN:
			Mode_Update(act_sensor.present);	//运行中才检测过线
			flag = flag_times;
			if(flag >= 17)
			{
				Control_SetTarget(0,0);	//到终点(第17次过线边沿),停车
				act_state = TASK_DONE;
				break;
			}

			//只在刚进新段时下角度命令,避免每拍清零微分基准
			if(flag != last_seg)
			{
				last_seg = flag;
				switch(flag%4)
				{
					case 1:	//直冲:40度,正常角度环
						Control_SetAngle(TASK_ANGLE_A);
						Control_SetAngleEnable(0);
						break;
					case 2:	//调整:目标-30度,使能交给下面每拍判断
						Control_SetAngle(TASK_ANGLE_B);
						break;
					case 3:	//直冲:140度,正常角度环
						Control_SetAngle(TASK_ANGLE_C);
						Control_SetAngleEnable(0);
						break;
					case 0:	//调整:目标210度,使能交给下面每拍判断
						Control_SetAngle(TASK_ANGLE_D);
						break;
					default:
						break;
				}
			}

			//调整段每拍判断:没到位就强制开角度环,到了就关
			switch(flag%4)
			{
				case 2:
					yaw = Control_GetYaw();
					Control_SetAngleEnable(yaw > TASK_ANGLE_B ? 1 : 0);
					break;
				case 0:
					yaw = Control_GetYaw();
					Control_SetAngleEnable(yaw < TASK_ANGLE_D ? 1 : 0);
					break;
				default:
					break;
			}

			//速度按奇偶给,和角度剧本独立
			if(flag_times % 2 == 1)
			{
				left = TASK_SPEED_STRAIGHT;
				right = TASK_SPEED_STRAIGHT;
			}
			else
			{
				left = TASK_SPEED_CURVE;
				right = TASK_SPEED_CURVE;
			}
			Control_SetTarget(left,right);
			break;

		case TASK_DONE:
			Control_SetTarget(0,0);	//终点保持停车,重新经子菜单/复位后从IDLE开始
			break;

		default:
			break;
	}
#endif
}

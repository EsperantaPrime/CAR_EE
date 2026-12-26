//控制层:任务状态机,上电自动发车,按flag_times编排分段角度剧本
#include "task.h"
#include "control.h"
#include "sensor.h"

//直线段目标速度,单位:每10ms编码器脉冲数
#define TASK_SPEED_STRAIGHT	30
//调整段目标速度,单位:每10ms编码器脉冲数
#define TASK_SPEED_CURVE	30

//直冲段目标角:实测弧线有效半径比标称40小约4.5cm,按35.5算(直径71),间距100
//对角线方位=atan(71/100)=35.37度;半径每小1cm角度约减0.73度
#define TASK_ANGLE_A	35.37f		//余1直冲目标角:A到C对角线
#define TASK_ANGLE_C	144.63f		//余3直冲目标角:180-35.37,B到D对角线
//调整段目标角:出弧线顶点时切线为0度/180度,再按对角角35.37度带入弧后交给循迹
#define TASK_ANGLE_B	-35.37f		//余2调整目标角:出C点(切线0度)转35.37度
#define TASK_ANGLE_D	215.37f		//余0调整目标角:出D点(切线180度)转35.37度

//起点线判定窗口:发车后走满该里程内压到的线才当起点线(不计过线);超出还没压到则视为无起点线
#define TASK_SYNC_WINDOW	5000	//约69cm(7244脉冲/米),小于直道100cm,不会把弧线入口当起点线

//直道漏检兜底:对角线约125cm(水平100/竖直75),按7244脉冲/米约9055脉冲,留5%余量
#define TASK_STRAIGHT_FALLBACK	9500	//超过对角线全长,只在漏压线时才触发

//路段计数:全局供控制/显示/遥测读
uint16_t flag_times;		//过线次数,初值1=起点直线段
static uint8_t last_line;	//上一拍是否在线上
static uint8_t sync_stage;	//起点对齐:0=等起点线,1=已压起点线等离开,2=正常过线计数
static uint8_t release_cnt;	//离开线连续拍数,2拍确认防抖动
static uint8_t skip_press;	//兜底切段后忽略下一次压线,防重复计数
static uint8_t aligned;		//1=起点线已对齐,直道里程兜底才生效
static uint32_t seg_pulses;	//本段累计编码器脉冲(左右平均)
static Sensor_Data act_sensor;	//本拍采样
static uint16_t last_seg;		//上次过线计数,用于检测进新段
static uint8_t adjust_done;	//调整段角度已到位(锁存,防Yaw回绕后再次开环)

static TaskState_t act_state;		//当前任务状态
static uint32_t start_ms;		//上电计时基准

//路段计数初始化:起点在直线段
static void Mode_Init(void)
{
	flag_times = 1;
	last_line = 0;
	sync_stage = 0;
	release_cnt = 0;
	skip_press = 0;
	aligned = 0;
	seg_pulses = 0;
}

//发车对齐:发车已压起点线就等离开,没压就等首次压到起点线,两步都不计过线
static void Mode_Sync(const Sensor_Data *d)
{
	uint8_t pressed = (d->count >= 1) ? 1 : 0;

	last_line = pressed;
	release_cnt = 0;
	skip_press = 0;
	aligned = 0;
	seg_pulses = 0;
	sync_stage = (pressed != 0) ? 1 : 0;
}

//过线检测:压线至少2路算压线(1拍确认),全0路算离开(2拍确认);起点线压/离都不计数
static void Mode_Update(const Sensor_Data *d)
{
	uint8_t pressed,released;

	if(sync_stage == 0)
	{
		//等起点线:首次压到线(≥1路)只作对齐,不计数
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
				aligned = 1;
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
		if(skip_press)
		{
			skip_press = 0;		//兜底已切段,这条是补检到的线,不重复计
		}
		else
		{
			flag_times++;
		}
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

void Task_Init(void)
{
	act_state = TASK_IDLE;
	start_ms = HAL_GetTick();
	last_seg = 0;
	Mode_Init();
}


//10ms周期调度
void Task_Task(void)
{
	int16_t left,right;
	int16_t al,ar;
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
				Mode_Sync(&act_sensor);	//起点线对齐:压线等离开,没压等首次压到线,都不计过线
				act_state = TASK_RUN;
			}
			Control_SetTarget(0,0);
			break;

		case TASK_RUN:
			//本段里程累计:上一拍左右实测脉冲取平均
			al = Control_GetActualLeft();
			ar = Control_GetActualRight();
			if(al < 0) al = -al;
			if(ar < 0) ar = -ar;
			seg_pulses += (uint32_t)((al + ar) / 2);

			//等起点线阶段走满对齐窗口仍没压到线:视为场地无起点线,直接进入正常计数(里程不清零)
			if(sync_stage == 0 && seg_pulses >= TASK_SYNC_WINDOW)
			{
				sync_stage = 2;
				aligned = 1;
				last_line = 0;
				release_cnt = 0;
			}

			Mode_Update(&act_sensor);	//起点线对齐 + 过线计数
			flag = flag_times;

			//直道漏检兜底:对齐后直道走满105%仍没压到线,强制切下一段(变偶数段开循迹)
			if(aligned && (flag % 2) == 1 && seg_pulses >= TASK_STRAIGHT_FALLBACK)
			{
				flag_times++;
				skip_press = 1;		//切段后补检到的线不重复计数
				seg_pulses = 0;
				flag = flag_times;
			}

			//只在刚进新段时下角度命令,避免每拍清零微分基准
			if(flag != last_seg)
			{
				last_seg = flag;
				seg_pulses = 0;		//新段里程从0量
				adjust_done = 0;		//新段重新允许角度环带入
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

			//调整段每拍判断:没到位就开角度环,到位后本段锁死关闭
			//原写法按yaw>-30(yaw<210)每拍重判,Yaw回绕到-135~0区间后条件又变真,
			//角度环会在弧线后半段以反向满幅offset重新介入,与循迹打架甚至把线甩掉
			switch(flag%4)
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
}

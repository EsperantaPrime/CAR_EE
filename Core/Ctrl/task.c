//控制层:任务状态机,上电自动发车
//TASK_CALIB=1:直线定标(只角度环保直,不参与循迹,定长到达自动停车并把脉冲显示到OLED)
//TASK_CALIB=0:转向新方案(直段原地校准->定长直行->原地扫线,弧线段循迹)
#include "task.h"
#include "control.h"
#include "sensor.h"

//定标模式开关:1=直线定标代码,0=正常分段方案
#define TASK_CALIB	1

//目标速度,单位:每10ms编码器脉冲数
#define TASK_SPEED	30

//直段定长:左右轮平均脉冲累加到该值后原地扫线(实车定标)
#define TASK_RUN_PULSES	9000

#if TASK_CALIB

#include "oled.h"

uint16_t flag_times = 1;		//保持奇数:控制层只开角度环,循迹不参与
static uint8_t cal_done;		//1=定标跑完已停车显示
static uint32_t cal_start_ms;	//上电计时基准
static uint32_t cal_l,cal_r,cal_a;	//定标结果:左/右/平均累计脉冲
static uint32_t cal_show_ms;	//上次重画时刻(防主菜单/串口刷屏覆盖)

//无符号整数转字符串,返回新结尾
static uint8_t* Cal_Num(uint32_t v,uint8_t *p)
{
	uint8_t tmp[10],n=0;
	do{ tmp[n++] = (uint8_t)('0'+v%10); v/=10; }while(v);
	while(n>0) *p++ = tmp[--n];
	return p;
}

//跑完一趟:OLED 显示左右轮与平均累计脉冲
static void Cal_Show(uint32_t l,uint32_t r,uint32_t a)
{
	uint8_t buf[16],*p;

	OLED_ClearRAM();
	OLED_ShowStr(0,0,(uint8_t *)"CAL",1);
	p=buf; *p++='L'; *p++=':'; p=Cal_Num(l,p); *p='\0';
	OLED_ShowStr(0,16,buf,2);
	p=buf; *p++='R'; *p++=':'; p=Cal_Num(r,p); *p='\0';
	OLED_ShowStr(0,32,buf,2);
	p=buf; *p++='A'; *p++=':'; p=Cal_Num(a,p); *p='\0';
	OLED_ShowStr(0,48,buf,2);
	OLED_RefreshRAM();
}

void Task_Init(void)
{
	cal_done = 0;
	cal_start_ms = HAL_GetTick();
	flag_times = 1;
}

//10ms周期调度:上电1s后回零直行,角度环保持0度,不做循迹
void Task_Task(void)
{
	uint32_t l,r,a;

	if(cal_done)
	{
		//定标结果页每200ms重画一次:主菜单Y刷新/串口消息触发的整屏重绘会盖掉它
		if(HAL_GetTick() - cal_show_ms >= 200)
		{
			cal_show_ms = HAL_GetTick();
			Cal_Show(cal_l,cal_r,cal_a);
		}
		return;
	}

	if(cal_start_ms == 0)
	{
		cal_start_ms = HAL_GetTick();
		return;
	}

	//第一阶段:上电等待1s
	if(HAL_GetTick() - cal_start_ms < 1000)
	{
		Control_SetTarget(0,0);
		return;
	}

	//第二阶段:还没发车(目标为0且未完成)时启动一次
	if(Control_GetTargetLeft() == 0 && Control_GetTargetRight() == 0)
	{
		Control_SetYawZero();		//取当前朝向为0度
		Control_ResetPulse();		//累计脉冲清零
		Control_SetAngle(0.0f);		//直行目标角0度
		Control_SetTarget(TASK_SPEED,TASK_SPEED);
	}

	Control_GetPulse(&l,&r);
	a = (l + r) / 2;
	if(a >= (uint32_t)TASK_RUN_PULSES)
	{
		Control_SetTarget(0,0);
		cal_l = l; cal_r = r; cal_a = a;
		Cal_Show(l,r,a);
		cal_show_ms = HAL_GetTick();
		cal_done = 1;
	}
}

#else

//直段预设角(相对发车朝向):A、C交替
#define TASK_ANGLE_A	35.37f
#define TASK_ANGLE_C	144.63f

//原地校准到位容差(度)
#define TASK_ANGLE_TOL	2.0f

//扫线范围:预设角左右各扫这么多度,到边界折返
#define TASK_SWEEP_RANGE	20.0f

//出弧判定:弧线段连续丢线拍数(10ms/拍)
#define TASK_LOST_CNT	3

//直段子步骤
enum { SEG_ROTATE = 0, SEG_DRIVE, SEG_SWEEP };

uint16_t flag_times;		//段计数:奇=直段 偶=弧线循迹
static uint8_t seg_step;	//直段子步骤
static uint8_t lost_cnt;	//弧线段连续丢线拍数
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
		if(act_sensor.present == 0) lost_cnt++;
		else lost_cnt = 0;
		if(lost_cnt >= TASK_LOST_CNT)
		{
			lost_cnt = 0;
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
				Control_SetTarget(TASK_SPEED,TASK_SPEED);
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

#endif

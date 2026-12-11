//控制层:任务状态机,上电延时自动发车,不做终点判断
#include "task.h"
#include "control.h"
#include "mode.h"
#include "sensor.h"

//上电到发车的延时,单位ms,留时间摆正车身并等IMU归零
#define TASK_START_DELAY	1000
//直线段目标速度,单位:每10ms编码器脉冲数,实车标定
#define TASK_SPEED_STRAIGHT	20
//弧线段目标速度,实车标定
#define TASK_SPEED_CURVE	15

static TaskState_t act_state;		//当前任务状态
static uint32_t start_ms;		//上电计时基准
static Sensor_Data act_sensor;	//本拍采样,只为取present喂mode

void Task_Init(void)
{
	act_state = TASK_IDLE;
	start_ms = HAL_GetTick();
	Mode_Init();
}

TaskState_t Task_GetState(void)
{
	return act_state;
}

//10ms周期调度
void Task_Task(void)
{
	int16_t left,right;

	Sensor_Read(&act_sensor);
	Mode_Update(act_sensor.present);

	switch(act_state)
	{
		case TASK_IDLE:
			//延时到就自动发车,这一拍仍给0速
			if(HAL_GetTick()-start_ms >= TASK_START_DELAY) act_state = TASK_RUN;
			Control_SetTarget(0,0);
			break;

		case TASK_RUN:
			if(Mode_Get() == MODE_STRAIGHT)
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

		default:
			break;
	}
}

//控制层:任务状态机,上电自动发车,按flag_times编排分段角度剧本
#include "task.h"
#include "control.h"
#include "mode.h"
#include "sensor.h"

//直线段目标速度,单位:每10ms编码器脉冲数(循迹调参基准30,速度定标后再修正)
#define TASK_SPEED_STRAIGHT	30
//弧线段目标速度,同上(暂与直道一致,速度定标后再修正)
#define TASK_SPEED_CURVE	30

#define TASK_ANGLE_A	40.0f		//余1直冲目标角
#define TASK_ANGLE_B	-30.0f		//余2调整目标角
#define TASK_ANGLE_C	140.0f		//余3直冲目标角
#define TASK_ANGLE_D	210.0f		//余0调整目标角,210度

static TaskState_t act_state;		//当前任务状态
static uint32_t start_ms;		//上电计时基准
static Sensor_Data act_sensor;	//本拍采样,只为取present喂mode
#if !LINE_TUNE
static uint16_t last_flag;		//上次过线计数,用于检测进新段
#endif

void Task_Init(void)
{
	act_state = TASK_IDLE;
	start_ms = HAL_GetTick();
#if !LINE_TUNE
	last_flag = 0;
#endif
	Mode_Init();
}


//10ms周期调度
void Task_Task(void)
{
#if !LINE_TUNE
	int16_t left,right;
	uint16_t flag;
	float yaw;
#endif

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

#if LINE_TUNE
		case TASK_RUN:
			//纯循迹调参:屏蔽角度剧本/过线/终点,固定基准速度,只让控制层叠循迹修正
			Control_SetTarget(LINE_TUNE_SPEED,LINE_TUNE_SPEED);
			break;
#else
		case TASK_RUN:
			Mode_Update(act_sensor.present);	//运行中才检测过线
			flag = Mode_GetFlag();
			if(flag >= 17)
			{
				Control_SetTarget(0,0);	//到终点(第17次过线边沿),停车
				act_state = TASK_DONE;
				break;
			}

			//只在刚进新段时下角度命令,避免每拍清零微分基准
			if(flag != last_flag)
			{
				last_flag = flag;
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
#endif

		case TASK_DONE:
			Control_SetTarget(0,0);	//终点保持停车,重新经子菜单/复位后从IDLE开始
			break;

		default:
			break;
	}
}

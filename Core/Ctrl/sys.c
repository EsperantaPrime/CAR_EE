//控制层:任务调度框架,SysTick时分调度+状态机+任务表
//实验室提供，需要研读
#include "sys.h"
#include "control.h"
#include "task.h"
#include "menu.h"
#include "serial.h"
#include "imu.h"
#include "vofa.h"
#include "usart.h"

/* ---------------- 状态机 ---------------- */
SYS_STATE_E g_system_state;	//当前系统状态

/* ---------------- 任务 ---------------- */
static uint8_t uart_display_lines[2][17] = {"waiting...",""};
static uint8_t paused_flag = 0;		//1=已切离子菜单并停车

//10ms:串口命令解析+串口页数据
static void SysTask_Uart(void)
{
	uint8_t line_buffer[SERIAL_ROW_LENGTH];
	uint8_t index,copy_length;

	if(!Serial_GetPacket((char *)line_buffer)) return;
	Control_ParseParam((char *)line_buffer);
	for(index=0;index<17;index++) uart_display_lines[1][index] = uart_display_lines[0][index];
	for(copy_length=0;copy_length<16 && line_buffer[copy_length]!='\0';copy_length++) uart_display_lines[0][copy_length] = line_buffer[copy_length];
	for(;copy_length<16;copy_length++) uart_display_lines[0][copy_length] = ' ';
	uart_display_lines[0][16] = '\0';
	Menu_SetUartLine(uart_display_lines[0],uart_display_lines[1]);
}

//10ms:Yaw送菜单+后台按键
static void SysTask_Menu(void)
{
	Menu_SetYaw(Control_GetYaw());
	Menu_Task();
}

//10ms:显示任务
static void SysTask_Disp(void)
{
	Menu_DispTask();
}

//10ms:主菜单页跑任务与控制,子菜单立即停车
static void SysTask_Run(void)
{
	if(Menu_GetPage() == MENU_PAGE_MAIN)
	{
		if(paused_flag) paused_flag = 0;
		Task_Task();
		Control_SetRun(1);
	}
	else
	{
		if(paused_flag == 0)
		{
			paused_flag = 1;
			Control_SetRun(0);
			Control_Stop();
		}
		Control_FlushEncoder();
	}
}

//50ms:VOFA 8通道遥测
static void SysTask_Vofa(void)
{
	VOFA_Send(Control_GetYaw(),Control_GetAngleTarget(),
	          Control_GetTargetLeft(),Control_GetTargetRight(),
	          Control_GetActualLeft(),Control_GetActualRight(),
	          crossing_count,(uint8_t)(crossing_count % 2 == 0));
}

/* ---------------- 任务表 ---------------- */
//字段:{所属状态,ready_flag,初值ms,重载ms,函数}
static TaskComponent_T task_table[] =
{
	{SYS_STATE_RUNNING, 0, 10, 10, SysTask_Uart},		//10ms:串口
	{SYS_STATE_RUNNING, 0, 10, 10, SysTask_Menu},		//10ms:菜单
	{SYS_STATE_RUNNING, 0, 10, 10, SysTask_Run},		//10ms:任务+控制
	{SYS_STATE_RUNNING, 0, 10, 10, SysTask_Disp},		//10ms:显示
	{SYS_STATE_RUNNING, 0, 50, 50, SysTask_Vofa},		//50ms:VOFA
};

/* ---------------- 系统函数 ---------------- */
static void TaskStartSchedule(void);

//IMU配置100Hz输出并保存
static void Sys_ImuSetRate100Hz(void)
{
	uint8_t rate_command[5] = {0xFF,0xAA,0x03,0x09,0x00};	//RRATE=100Hz
	uint8_t save_command[5] = {0xFF,0xAA,0x00,0x00,0x00};	//SAVE

	HAL_Delay(1000);	//上电等1s待IMU稳定
	HAL_UART_Transmit(&huart2,rate_command,5,100);
	HAL_Delay(100);
	HAL_UART_Transmit(&huart2,save_command,5,100);
	HAL_Delay(100);
}

//系统初始化:状态机+应用模块
void SysInit(void)
{
	g_system_state = SYS_STATE_INITIAL;

	Control_Init();
	Serial_Init();
	uart2_init(115200);
	Sys_ImuSetRate100Hz();
	Task_Init();
	Menu_Init();
}

//切到运行状态并启动任务调度
void SysRun(void)
{
	g_system_state = SYS_STATE_RUNNING;
	TaskStartSchedule();
}

//任务调度:遍历任务表,ready_flag==1则执行并清0
static void TaskStartSchedule(void)
{
	uint8_t index,task_count;

	task_count = (uint8_t)(sizeof(task_table)/sizeof(task_table[0]));
	while(1)
	{
		for(index=0;index<task_count;index++)
		{
			if(task_table[index].ready_flag)
			{
				task_table[index].task_function();
				task_table[index].ready_flag = 0;
			}
		}
	}
}

//1ms时基:对当前状态的任务倒计时,到点置ready_flag
void TaskTimeSliceManage(void)
{
	uint8_t index,task_count;

	task_count = (uint8_t)(sizeof(task_table)/sizeof(task_table[0]));
	for(index=0;index<task_count;index++)
	{
		if(task_table[index].state_id == (uint8_t)g_system_state && task_table[index].time_count)
		{
			task_table[index].time_count--;
			if(task_table[index].time_count == 0)
			{
				task_table[index].time_count = task_table[index].time_reload;
				task_table[index].ready_flag = 1;
			}
		}
	}
}

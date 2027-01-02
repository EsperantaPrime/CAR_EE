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
SYS_FLAG_STA_E g_eSysFlagManage;	//当前系统状态

/* ---------------- 任务 ---------------- */
static uint8_t s_uart_show[2][17] = {"waiting...",""};
static uint8_t s_paused = 0;		//1=已切离子菜单并停车

//10ms:串口命令解析+串口页数据
static void SysTask_Uart(void)
{
	uint8_t buf[SERIAL_ROW_LENGTH];
	uint8_t i,n;

	if(!Serial_GetPacket((char *)buf)) return;
	Control_ParseParam((char *)buf);
	for(i=0;i<17;i++) s_uart_show[1][i] = s_uart_show[0][i];
	for(n=0;n<16 && buf[n]!='\0';n++) s_uart_show[0][n] = buf[n];
	for(;n<16;n++) s_uart_show[0][n] = ' ';
	s_uart_show[0][16] = '\0';
	Menu_SetUartLine(s_uart_show[0],s_uart_show[1]);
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
		if(s_paused) s_paused = 0;
		Task_Task();
		Control_SetRun(1);
	}
	else
	{
		if(s_paused == 0)
		{
			s_paused = 1;
			Control_SetRun(0);
			Control_Stop();
		}
		Control_FlushEncoder();
	}
}

//50ms:VOFA+波形输出
static void SysTask_Vofa(void)
{
	vofa_draw_graphical(VOFA_DRAW_FLAG);
}

//10ms:调试模式使能控制环,速度目标与参数由VOFA下发
static void SysTask_Debug(void)
{
	Control_SetRun(1);
}

/* ---------------- 任务表 ---------------- */
//字段:{所属状态,Run,初值ms,重载ms,函数}
static TaskComps_T g_tTaskComps[] =
{
	{SYS_STA_RUN, 0, 10, 10, SysTask_Uart},		//10ms:串口
	{SYS_STA_RUN, 0, 10, 10, SysTask_Menu},		//10ms:菜单
	{SYS_STA_RUN, 0, 10, 10, SysTask_Run},		//10ms:任务+控制
	{SYS_STA_RUN, 0, 10, 10, SysTask_Disp},		//10ms:显示
	{SYS_STA_RUN, 0, 50, 50, SysTask_Vofa},		//50ms:VOFA

	{SYS_STA_DEBUG, 0, 10, 10, SysTask_Uart},		//DEBUG:10ms串口
	{SYS_STA_DEBUG, 0, 10, 10, SysTask_Menu},		//DEBUG:10ms菜单
	{SYS_STA_DEBUG, 0, 10, 10, SysTask_Debug},		//DEBUG:10ms控制环使能
	{SYS_STA_DEBUG, 0, 10, 10, SysTask_Disp},		//DEBUG:10ms显示
	{SYS_STA_DEBUG, 0, 50, 50, SysTask_Vofa},		//DEBUG:50msVOFA
};

/* ---------------- 系统函数 ---------------- */
static void TaskStartSchedule(void);

//IMU配置100Hz输出并保存
static void Sys_ImuSetRate100Hz(void)
{
	uint8_t rate[5] = {0xFF,0xAA,0x03,0x09,0x00};	//RRATE=100Hz
	uint8_t save[5] = {0xFF,0xAA,0x00,0x00,0x00};	//SAVE

	HAL_Delay(1000);	//上电等1s待IMU稳定
	HAL_UART_Transmit(&huart2,rate,5,100);
	HAL_Delay(100);
	HAL_UART_Transmit(&huart2,save,5,100);
	HAL_Delay(100);
}

//系统初始化:状态机+应用模块
void SysInit(void)
{
	g_eSysFlagManage = SYS_STA_INIT;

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
	g_eSysFlagManage = SYS_STA_RUN;
	TaskStartSchedule();
}

//任务调度:遍历任务表,Run==1则执行并清0
static void TaskStartSchedule(void)
{
	uint8_t i,n;

	n = (uint8_t)(sizeof(g_tTaskComps)/sizeof(g_tTaskComps[0]));
	while(1)
	{
		for(i=0;i<n;i++)
		{
			if(g_tTaskComps[i].Run)
			{
				g_tTaskComps[i].pTaskFunc();
				g_tTaskComps[i].Run = 0;
			}
		}
	}
}

//1ms时基:对当前状态的任务倒计时,到点置Run
void TaskTimeSliceManage(void)
{
	uint8_t i,n;

	n = (uint8_t)(sizeof(g_tTaskComps)/sizeof(g_tTaskComps[0]));
	for(i=0;i<n;i++)
	{
		if(g_tTaskComps[i].SysStaID == (uint8_t)g_eSysFlagManage && g_tTaskComps[i].TimCount)
		{
			g_tTaskComps[i].TimCount--;
			if(g_tTaskComps[i].TimCount == 0)
			{
				g_tTaskComps[i].TimCount = g_tTaskComps[i].TimRload;
				g_tTaskComps[i].Run = 1;
			}
		}
	}
}

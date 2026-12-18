//控制层:任务调度框架,SysTick时分调度+状态机+任务表,由main调用SysInit/SysRun
#include "sys.h"
#include "control.h"
#include "task.h"
#include "menu.h"
#include "serial.h"
#include "imu.h"
#include "vofa.h"
#include "mode.h"

/* =============================状态机============================= */
/* 状态机标志位 */
SYS_FLAG_STA_E g_eSysFlagManage;	//系统标志位管理

/* =============================应用任务============================= */
static uint8_t s_uart_show[2][17] = {"waiting...",""};

//10ms:串口命令解析 + 串口页数据更新
static void SysTask_Uart(void)
{
	uint8_t buf[SERIAL_ROW_LENGTH];
	uint8_t i,n;

	if(!Serial_GetPacket((char *)buf)) return;
	Control_ParseParam((char *)buf);	//参数命令先解析,普通文本会被忽略
	for(i=0;i<17;i++) s_uart_show[1][i] = s_uart_show[0][i];
	for(n=0;n<16 && buf[n]!='\0';n++) s_uart_show[0][n] = buf[n];
	for(;n<16;n++) s_uart_show[0][n] = ' ';
	s_uart_show[0][16] = '\0';
	Menu_SetUartLine(s_uart_show[0],s_uart_show[1]);
}

//10ms:IMU数据喂菜单 + 菜单按键/刷新
static void SysTask_Menu(void)
{
	Menu_SetAccel(stcAccel.az);
	Menu_SetYaw(Yaw());
	Menu_Task();
}

//10ms:主菜单页才跑闭环(任务状态机 + 控制)
static void SysTask_Run(void)
{
	if(Menu_GetPage() == MENU_PAGE_MAIN)
	{
		Task_Task();
		Control_Task();
	}
}

//50ms:VOFA 8通道遥测
static void SysTask_Vofa(void)
{
	VOFA_Send(Yaw(),Control_GetAngleTarget(),
	          Control_GetTargetLeft(),Control_GetTargetRight(),
	          Control_GetActualLeft(),Control_GetActualRight(),
	          Mode_GetFlag(),Mode_Get());
}

/* =============================任务汇总============================= */
//任务表:字段 {所属状态, Run, TimCount初值(ms), TimRload重载值(ms), 任务函数}
static TaskComps_T g_tTaskComps[] =
{
	//---- RUN:完整功能(菜单+分段剧本+控制闭环+VOFA) ----
	{SYS_STA_RUN, 0, 10, 10, SysTask_Uart},		//10ms:串口命令解析/串口页
	{SYS_STA_RUN, 0, 10, 10, SysTask_Menu},		//10ms:IMU喂菜单+菜单按键/刷新
	{SYS_STA_RUN, 0, 10, 10, SysTask_Run},		//10ms:分段剧本+角度/循迹/速度闭环
	{SYS_STA_RUN, 0, 50, 50, SysTask_Vofa},		//50ms:VOFA遥测
};

/* =============================系统函数============================= */
static void TaskStartSchedule(void);

//系统初始化:状态机 + 应用模块(外设MX_*_Init在main中已完成)
void SysInit(void)
{
	/* 系统参数初始化(状态机) */
	g_eSysFlagManage = SYS_STA_INIT;

	/* 应用模块初始化 */
	Control_Init();		//按键/PID/PWM/编码器/灰度/OLED/菜单
	Serial_Init();
	uart2_init(115200);
	Task_Init();
}

//运行:切到运行状态并开启任务调度(不返回)
void SysRun(void)
{
	//切换状态机,进入运行状态
	g_eSysFlagManage = SYS_STA_RUN;

	//开启任务调度管理
	TaskStartSchedule();
}

//任务调度:遍历所有任务,Run==1就执行一次并清0(协作式,不抢占)
static void TaskStartSchedule(void)
{
	uint8_t i,n;

	n = (uint8_t)(sizeof(g_tTaskComps)/sizeof(g_tTaskComps[0]));
	while(1)
	{
		//遍历所有任务
		for(i=0;i<n;i++)
		{
			//如果任务需要执行
			if(g_tTaskComps[i].Run)
			{
				//执行任务
				g_tTaskComps[i].pTaskFunc();
				//执行完任务后,将任务标记为不可运行
				g_tTaskComps[i].Run = 0;
			}
		}
	}
}

//时间切片管理(1ms,SysTick调用):只对当前状态的任务倒计时
void TaskTimeSliceManage(void)
{
	uint8_t i,n;

	n = (uint8_t)(sizeof(g_tTaskComps)/sizeof(g_tTaskComps[0]));
	//遍历所有任务
	for(i=0;i<n;i++)
	{
		//属于当前状态的任务 且 计时器不为0
		if(g_tTaskComps[i].SysStaID == (uint8_t)g_eSysFlagManage && g_tTaskComps[i].TimCount)
		{
			//计时器减1
			g_tTaskComps[i].TimCount--;
			//减到0:重载并置可运行
			if(g_tTaskComps[i].TimCount == 0)
			{
				g_tTaskComps[i].TimCount = g_tTaskComps[i].TimRload;
				g_tTaskComps[i].Run = 1;
			}
		}
	}
}

//控制层:任务调度框架,SysTick时分调度+状态机+任务表,由main调用SysInit/SysRun
#include "sys.h"
#include "control.h"
#include "task.h"
#include "menu.h"
#include "serial.h"
#include "imu.h"
#include "vofa.h"
#include "usart.h"	//huart2:给IMU发配置指令
#include "oled.h"	//上电校准提示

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

//10ms:Yaw喂菜单 + 后台按键处理(只改状态/置信号量,不刷屏)
static void SysTask_Menu(void)
{
	Menu_SetYaw(Control_GetYaw());
	Menu_Task();
}

//10ms:显示任务,信号量置位才刷OLED
static void SysTask_Disp(void)
{
	Menu_DispTask();
}

static uint8_t s_paused = 0;	//1=已切离主菜单并停车

//10ms:主菜单页跑闭环(剧本+控制);切入子菜单立即停车,回主菜单沿用原零位/原段继续
static void SysTask_Run(void)
{
	if(Menu_GetPage() == MENU_PAGE_MAIN)
	{
		if(s_paused) s_paused = 0;	//只解除暂停,不Task_Init/不重新校零,原段原零位继续
		Task_Task();			//分段剧本(10ms主循环)
		Control_SetRun(1);		//控制环改由SysTick 10ms中断执行
	}
	else
	{
		if(s_paused == 0)
		{
			s_paused = 1;
			Control_SetRun(0);	//先停中断控制
			Control_Stop();		//进子菜单立刻刹车,防止PWM保持上一拍跑飞
		}
		Control_FlushEncoder();	//暂停期间持续清编码器,防手拨/残余计数累积
	}
}

//50ms:VOFA 8通道遥测
static void SysTask_Vofa(void)
{
	VOFA_Send(Control_GetYaw(),Control_GetAngleTarget(),
	          Control_GetTargetLeft(),Control_GetTargetRight(),
	          Control_GetActualLeft(),Control_GetActualRight(),
	          flag_times,(uint8_t)(flag_times % 2 == 0));
}

/* =============================任务汇总============================= */
//任务表:字段 {所属状态, Run, TimCount初值(ms), TimRload重载值(ms), 任务函数}
static TaskComps_T g_tTaskComps[] =
{
	//---- RUN:完整功能(菜单+分段剧本+控制闭环+VOFA) ----
	{SYS_STA_RUN, 0, 10, 10, SysTask_Uart},		//10ms:串口命令解析/串口页
	{SYS_STA_RUN, 0, 10, 10, SysTask_Menu},		//10ms:Yaw喂菜单+菜单按键/刷新
	{SYS_STA_RUN, 0, 10, 10, SysTask_Run},		//10ms:分段剧本+角度/循迹/速度闭环
	{SYS_STA_RUN, 0, 10, 10, SysTask_Disp},		//10ms:显示任务(信号量触发刷OLED)
	{SYS_STA_RUN, 0, 50, 50, SysTask_Vofa},		//50ms:VOFA遥测
};

/* =============================系统函数============================= */
static void TaskStartSchedule(void);

//给IMU模块配置100Hz输出(默认10Hz):单轴标准下行 FF AA 地址 低 高
//RRATE(0x03)写0x0009=100Hz,SAVE(0x00)写0x0000保存
static void Sys_ImuSetRate100Hz(void)
{
	uint8_t rate[5] = {0xFF,0xAA,0x03,0x09,0x00};	//0x03=RRATE,9=100Hz
	uint8_t save[5] = {0xFF,0xAA,0x00,0x00,0x00};	//保存

	HAL_Delay(300);	//等模块上电稳定
	HAL_UART_Transmit(&huart2,rate,5,100);
	HAL_Delay(100);
	HAL_UART_Transmit(&huart2,save,5,100);
	HAL_Delay(100);
}

//上电零偏校准开关:1=每次上电静置10s做零偏校准(模块保存),验证完后改0可省去等待
//模块校准结果已SAVE到内部,不是每次上电都必须重做,改0跳过11s等待
#define IMU_CALIB_ON_BOOT	0

//上电IMU零偏校准:单轴模块CALSE(0x01)写1进入,静置10s自动完成并回写零偏,再保存
static void Sys_ImuBiasCal(void)
{
#if IMU_CALIB_ON_BOOT
	uint8_t enter[5] = {0xFF,0xAA,0x01,0x01,0x00};	//CALSE=1 进入零偏校准
	uint8_t save[5]  = {0xFF,0xAA,0x00,0x00,0x00};	//保存

	OLED_ClearRAM();
	OLED_ShowStr(0,16,(uint8_t *)"IMU BIAS CAL",2);
	OLED_ShowStr(0,32,(uint8_t *)"KEEP STILL 10s",2);
	OLED_RefreshRAM();
	HAL_UART_Transmit(&huart2,enter,5,100);
	HAL_Delay(11000);	//校准时长=GBAISTIME默认10s,期间模块不停发数据
	HAL_UART_Transmit(&huart2,save,5,100);
	HAL_Delay(100);
	OLED_ClearRAM();
	OLED_ShowStr(0,24,(uint8_t *)"CAL DONE",2);
	OLED_RefreshRAM();
	HAL_Delay(600);
#endif
}

//系统初始化:状态机 + 应用模块(外设MX_*_Init在main中已完成)
void SysInit(void)
{
	/* 系统参数初始化(状态机) */
	g_eSysFlagManage = SYS_STA_INIT;

	/* 应用模块初始化 */
	Control_Init();		//按键/PID/PWM/编码器/灰度/OLED/菜单
	Serial_Init();
	uart2_init(115200);
	Sys_ImuSetRate100Hz();	//角度环10ms周期,IMU必须100Hz输出(默认10Hz太滞后)
	Sys_ImuBiasCal();	//上电静态零偏校准,需保持静止约7s
	Task_Init();
	Menu_Init();		//校准提示后重画主菜单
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

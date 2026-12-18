//控制层:任务调度框架,SysTick时分调度+状态机+任务表,由main调用SysInit/SysRun
#include "sys.h"
#include "control.h"
#include "task.h"
#include "menu.h"
#include "sensor.h"
#include "encoder.h"
#include "key.h"
#include "serial.h"
#include "imu.h"
#include "vofa.h"
#include "mode.h"
#include "motor.h"
#include "oled.h"

//上电进入的状态:SYS_STA_DEBUG=考核演示(灰度+编码器->OLED),SYS_STA_RUN=H题正式跑
#define SYS_BOOT_STATE		SYS_STA_DEBUG

/* =============================状态机============================= */
/* 状态机标志位 */
SYS_FLAG_STA_E g_eSysFlagManage;	//系统标志位管理(在各任务里按需修改)

/* =============================DEBUG任务============================= */
static Sensor_Data s_dbg_gray;		//12路灰度采样结果(数值化)
static int32_t s_dbg_enc_l = 0;		//左编码器累计脉冲
static int32_t s_dbg_enc_r = 0;		//右编码器累计脉冲

//10ms:12路灰度读入并数值化(mask/count/present/position)
static void SysTask_DebugGrayRead(void)
{
	Sensor_Read(&s_dbg_gray);
}

//10ms:左右编码器读入并累计
static void SysTask_DebugEncRead(void)
{
	s_dbg_enc_l += Encoder_ReadClear(left);
	s_dbg_enc_r += Encoder_ReadClear(right);
}

//无符号整数转十进制字符串
static char *Sys_PutUint(char *p,uint32_t v)
{
	char tmp[12];
	uint8_t n = 0;

	do
	{
		tmp[n++] = (char)('0' + v%10);
		v /= 10;
	}while(v);
	while(n > 0) *p++ = tmp[--n];
	return p;
}

//有符号整数转十进制字符串
static char *Sys_PutInt(char *p,int32_t v)
{
	if(v < 0)
	{
		*p++ = '-';
		return Sys_PutUint(p,(uint32_t)(-v));
	}
	return Sys_PutUint(p,(uint32_t)v);
}

//字符串追加
static char *Sys_PutStr(char *p,const char *s)
{
	while(*s) *p++ = *s++;
	return p;
}

//显示限幅:控制单行不超16字符(8x16字体),超范围按±9999显示
static int32_t Sys_ShowClamp(int32_t v)
{
	if(v > 9999) return 9999;
	if(v < -9999) return -9999;
	return v;
}

//200ms:OLED同屏显示:12路灰度数值化值 + 左右编码器值
static void SysTask_DebugShow(void)
{
	char buf[20];
	char *p;
	uint8_t i;

	OLED_ClearRAM();

	//第1行:12路灰度位图(bit0=第0路)
	p = buf;
	p = Sys_PutStr(p,"G:");
	for(i=0;i<SENSOR_COUNT;i++)
	{
		*p++ = (s_dbg_gray.mask & (uint16_t)(1u<<i)) ? '1' : '0';
	}
	*p = '\0';
	OLED_ShowStr(0,0,(uint8_t *)buf,2);

	//第2行:灰度数值化值:position(加权位置)和count(压线路数)
	p = buf;
	p = Sys_PutStr(p,"P:");
	p = Sys_PutInt(p,(int32_t)s_dbg_gray.position);
	p = Sys_PutStr(p," N:");
	p = Sys_PutInt(p,(int32_t)s_dbg_gray.count);
	*p = '\0';
	OLED_ShowStr(0,16,(uint8_t *)buf,2);

	//第3行:左右编码器累计脉冲
	p = buf;
	p = Sys_PutStr(p,"L:");
	p = Sys_PutInt(p,Sys_ShowClamp(s_dbg_enc_l));
	p = Sys_PutStr(p," R:");
	p = Sys_PutInt(p,Sys_ShowClamp(s_dbg_enc_r));
	*p = '\0';
	OLED_ShowStr(0,32,(uint8_t *)buf,2);

	//第4行:按键提示
	OLED_ShowStr(0,48,(uint8_t *)"B11:CLR C13:RUN",2);

	OLED_RefreshRAM();
}

//20ms:PB11清零编码器累计,PC13切到RUN(H题正式跑)
static void SysTask_DebugKey(void)
{
	uint8_t key = Key_Scan();

	if(key & KEY_PB11)
	{
		s_dbg_enc_l = 0;
		s_dbg_enc_r = 0;
	}
	if(key & KEY_PC13)
	{
		Task_Init();					//重等1s发车,复位分段状态
		g_eSysFlagManage = SYS_STA_RUN;
	}
}

/* =============================RUN任务============================= */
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
	IMU_Accel acc;

	IMU_GetAccel(&acc);
	Menu_SetAccel(acc.z);
	Menu_SetYaw(IMU_GetYaw());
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
	VOFA_Send(IMU_GetYaw(),Control_GetAngleTarget(),
	          Control_GetTargetLeft(),Control_GetTargetRight(),
	          Control_GetActualLeft(),Control_GetActualRight(),
	          Mode_GetFlag(),Mode_Get());
}

/* =============================STOP任务============================= */
//10ms:两轮PWM=0刹车
static void SysTask_Brake(void)
{
	Motor_SetPWM(0,0);
}

/* =============================任务汇总============================= */
//任务表:字段 {所属状态, Run, TimCount初值(ms), TimRload重载值(ms), 任务函数}
static TaskComps_T g_tTaskComps[] = 
{
	//以DEBUG状态为例:{DEBUG状态,不运行,初值10ms,重载10ms,运行DebugTask}
	//---- DEBUG:考核演示(12路灰度+编码器->OLED) ----
	{SYS_STA_DEBUG, 0, 10,  10,  SysTask_DebugGrayRead},	//10ms:灰度读入并数值化
	{SYS_STA_DEBUG, 0, 10,  10,  SysTask_DebugEncRead},		//10ms:左右编码器读入并累计
	{SYS_STA_DEBUG, 0, 200, 200, SysTask_DebugShow},		//200ms:OLED显示灰度值与编码器值
	{SYS_STA_DEBUG, 0, 20,  20,  SysTask_DebugKey},			//20ms:PB11清零/PC13进入RUN

	//---- RUN:H题正式运行(原完整功能) ----
	{SYS_STA_RUN,   0, 10,  10,  SysTask_Uart},				//10ms:串口命令解析/串口页
	{SYS_STA_RUN,   0, 10,  10,  SysTask_Menu},				//10ms:IMU喂菜单+菜单任务
	{SYS_STA_RUN,   0, 10,  10,  SysTask_Run},				//10ms:分段任务+控制闭环
	{SYS_STA_RUN,   0, 50,  50,  SysTask_Vofa},				//50ms:VOFA遥测

	//---- STOP:停车 ----
	{SYS_STA_STOP,  0, 10,  10,  SysTask_Brake},			//10ms:两轮刹车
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
	IMU_Init();
	Task_Init();
}

//运行:切到上电状态并开启任务调度(不返回)
void SysRun(void)
{
	//切换状态机,进入上电状态
	g_eSysFlagManage = SYS_BOOT_STATE;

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

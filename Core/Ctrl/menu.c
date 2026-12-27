//控制层:OLED多级菜单,只调oled/key/sensor,不改驱动
#include "menu.h"
#include "oled.h"
#include "key.h"
#include "sensor.h"
#include "task.h"
#include "control.h"

/* ---------------- 宏定义 ---------------- */
#define MENU_ROW		16		//选项行高
#define MENU_MAIN_CNT	4		//主菜单选项数,不含标题
#define MENU_SET_CNT	3		//系统设置项数
#define MENU_LANG_CNT	3		//语言选项数
#define MENU_LIVE_MS	200		//实时页面刷新间隔,ms
#define MENU_TITLE_H	16		//标题行高
#define MENU_ROWS		3		//标题下显示3项

/* ---------------- 菜单项 ---------------- */
static uint8_t *const g_main_menu[MENU_MAIN_CNT + 1] =
{
	(uint8_t *)"主菜单",
	(uint8_t *)"IMU数据",
	(uint8_t *)"串口消息",
	(uint8_t *)"灰度数据",
	(uint8_t *)"系统设置",
};

static uint8_t *const g_IMU_menu[MENU_SET_CNT - 2] =
{
	(uint8_t *)"> 返回",
};

static uint8_t *const g_UART_menu[MENU_SET_CNT - 2] =
{
	(uint8_t *)"> 返回",
};

static uint8_t *const g_set_menu[MENU_SET_CNT] =
{
	(uint8_t *)"时间设置",
	(uint8_t *)"语言选择",
	(uint8_t *)"> 返回",
};

static uint8_t *const g_lang_menu[MENU_LANG_CNT] =
{
	(uint8_t *)"Chinese",
	(uint8_t *)"English",
	(uint8_t *)"> 返回",
};

/* ---------------- 变量 ---------------- */
static uint8_t g_page;			//当前页面
static uint8_t g_cursor;		//光标位置
static uint8_t g_disp_sem;		//显示信号量,1=待刷新
static uint32_t g_live_tick;	//实时页面上次刷新时刻
static Sensor_Data g_sensor;	//灰度页数据

static uint8_t g_uart0[17] = "waiting...";	//串口页第1行
static uint8_t g_uart1[17] = "\0";			//串口页第2行

static float g_yaw;		//航向角,度
static uint8_t g_lang;	//0=Chinese,1=English

/* ---------------- 绘制辅助 ---------------- */
//整行反白
static void Menu_InvertRow(uint8_t y)
{
	uint8_t page = (uint8_t)(y/8);
	uint8_t x;
	for(x=0;x<SCREEN_COLUMN;x++)
	{
		ScreenBuffer[page][x] ^= 0xFF;
		ScreenBuffer[page+1][x] ^= 0xFF;
	}
}

//整数格式化为"12.3"(入参放大10倍)
static void Menu_Fmt1(int16_t v,uint8_t *buf)
{
	uint8_t n=0,t=0,neg=0;
	uint8_t tmp[6];
	int16_t a,whole;
	uint8_t frac;

	a = v;
	if(a<0){ neg=1; a=(int16_t)(-a); }
	whole = (int16_t)(a/10);
	frac = (uint8_t)(a%10);
	if(neg) buf[n++]='-';
	if(whole==0) buf[n++]='0';
	while(whole>0){ tmp[t++]=(uint8_t)(whole%10+'0'); whole/=10; }
	while(t>0) buf[n++]=tmp[--t];
	buf[n++]='.';
	buf[n++]=(uint8_t)(frac+'0');
	buf[n]='\0';
}

/* ---------------- 页面绘制 ---------------- */
//主菜单:标题固定,选项滚动3行
static void Menu_DrawMain(void)
{
	uint8_t i,idx,y;
	uint8_t top = (uint8_t)(((g_cursor-1)/MENU_ROWS)*MENU_ROWS + 1);

	OLED_ClearRAM();
	OLED_ShowChinese(0,0,g_main_menu[0]);
	for(i=0;i<MENU_ROWS;i++)
	{
		idx = (uint8_t)(top+i);
		if(idx>MENU_MAIN_CNT) break;
		y = (uint8_t)(MENU_TITLE_H+i*MENU_ROW);
		OLED_ShowChinese(0,(int16_t)y,g_main_menu[idx]);
		if(idx==g_cursor) Menu_InvertRow(y);
	}
	OLED_RefreshRAM();
}

//IMU页:显示Yaw
static void Menu_DrawImu(void)
{
	uint8_t buf[24];
	int16_t t;

	OLED_ClearRAM();
	OLED_ShowChinese(0,0,(uint8_t *)"航向角");
	t = (int16_t)(g_yaw*10.0f);
	Menu_Fmt1(t,buf);
	OLED_ShowStr(0,24,(uint8_t *)buf,2);
	OLED_ShowChinese(0,48,g_IMU_menu[0]);
	OLED_RefreshRAM();
}

//串口页:标题+两行消息+返回
static void Menu_DrawUart(void)
{
	OLED_ClearRAM();
	OLED_ShowChinese(0,0,(uint8_t *)"串口消息");
	OLED_ShowStr(0,16,g_uart0,2);
	OLED_ShowStr(0,32,g_uart1,2);
	OLED_ShowChinese(0,48,g_UART_menu[0]);
	OLED_RefreshRAM();
}

//灰度页:11位状态+P/C+F/O/C
static void Menu_DrawGray(void)
{
	uint8_t buf[32],i,n;
	uint8_t tmp[6];
	int16_t v;
	uint16_t fl;
	uint8_t cnt;

	OLED_ClearRAM();
	OLED_ShowChinese(0,0,(uint8_t *)"灰度数据");
	for(i=0;i<SENSOR_COUNT;i++)
		buf[i] = (g_sensor.mask & (1u<<i)) ? '1' : '0';
	buf[SENSOR_COUNT] = '\0';
	OLED_ShowStr(0,16,buf,2);

	//P:position(负左正右) C:压线路数
	n = 0;
	buf[n++] = 'P'; buf[n++] = ':';
	v = g_sensor.position;
	if(v < 0){ buf[n++] = '-'; v = (int16_t)(-v); }
	i = 0;
	do { tmp[i++] = (uint8_t)('0' + v%10); v /= 10; }while(v && i < 6);
	while(i > 0) buf[n++] = tmp[--i];
	buf[n++] = ' '; buf[n++] = 'C'; buf[n++] = ':';
	cnt = g_sensor.count;
	if(cnt >= 10){ buf[n++] = (uint8_t)('0' + cnt/10); cnt %= 10; }
	buf[n++] = (uint8_t)('0' + cnt);
	buf[n] = '\0';
	OLED_ShowStr(0,32,buf,1);

	//F:过线计数 O:角度环差速 C:循迹修正
	fl = flag_times;
	n = 0;
	buf[n++] = 'F'; buf[n++] = ':';
	i = 0;
	do { tmp[i++] = (uint8_t)('0' + fl%10); fl /= 10; }while(fl && i < 6);
	while(i > 0) buf[n++] = tmp[--i];
	buf[n++] = ' '; buf[n++] = 'O'; buf[n++] = ':';
	v = Control_GetOffset();
	if(v < 0){ buf[n++] = '-'; v = (int16_t)(-v); }
	i = 0;
	do { tmp[i++] = (uint8_t)('0' + v%10); v /= 10; }while(v && i < 6);
	while(i > 0) buf[n++] = tmp[--i];
	buf[n++] = ' '; buf[n++] = 'C'; buf[n++] = ':';
	v = Control_GetCorrect();
	if(v < 0){ buf[n++] = '-'; v = (int16_t)(-v); }
	i = 0;
	do { tmp[i++] = (uint8_t)('0' + v%10); v /= 10; }while(v && i < 6);
	while(i > 0) buf[n++] = tmp[--i];
	buf[n] = '\0';
	OLED_ShowStr(0,40,buf,1);

	//弧段定标:S进弧角 E出弧角 T拍数
	n = 0;
	buf[n++] = 'S'; buf[n++] = ':';
	Menu_Fmt1(arc_cal_yaw_s,&buf[n]);
	while(buf[n] != '\0') n++;
	buf[n++] = ' '; buf[n++] = 'E'; buf[n++] = ':';
	Menu_Fmt1(arc_cal_yaw_e,&buf[n]);
	while(buf[n] != '\0') n++;
	buf[n++] = ' '; buf[n++] = 'T'; buf[n++] = ':';
	v = (int16_t)arc_cal_ticks;
	i = 0;
	do { tmp[i++] = (uint8_t)('0' + v%10); v /= 10; }while(v && i < 5);
	while(i > 0) buf[n++] = tmp[--i];
	buf[n] = '\0';
	OLED_ShowStr(0,48,buf,1);

	//弧段定标:L/R左右累计脉冲
	n = 0;
	buf[n++] = 'L'; buf[n++] = ':';
	v = (int16_t)arc_cal_pl;
	i = 0;
	do { tmp[i++] = (uint8_t)('0' + v%10); v /= 10; }while(v && i < 6);
	while(i > 0) buf[n++] = tmp[--i];
	buf[n++] = ' '; buf[n++] = 'R'; buf[n++] = ':';
	v = (int16_t)arc_cal_pr;
	i = 0;
	do { tmp[i++] = (uint8_t)('0' + v%10); v /= 10; }while(v && i < 6);
	while(i > 0) buf[n++] = tmp[--i];
	buf[n] = '\0';
	OLED_ShowStr(0,56,buf,1);

	OLED_RefreshRAM();
}

//系统设置页
static void Menu_DrawSet(void)
{
	uint8_t i,y;

	OLED_ClearRAM();
	OLED_ShowChinese(0,0,(uint8_t *)"系统设置");
	for(i=0;i<MENU_SET_CNT;i++)
	{
		y = (uint8_t)(MENU_TITLE_H+i*MENU_ROW);
		OLED_ShowChinese(0,(int16_t)y,g_set_menu[i]);
		if(i==g_cursor) Menu_InvertRow(y);
	}
	OLED_RefreshRAM();
}

//时间设置页:显示开机时长
static void Menu_DrawTime(void)
{
	uint8_t buf[12];
	uint32_t sec = HAL_GetTick()/1000;
	uint32_t h = sec/3600;
	uint8_t m = (uint8_t)((sec%3600)/60);
	uint8_t s = (uint8_t)(sec%60);
	uint8_t n=0;

	if(h>99) h=99;
	buf[n++]=(uint8_t)('0'+h/10);
	buf[n++]=(uint8_t)('0'+h%10);
	buf[n++]=':';
	buf[n++]=(uint8_t)('0'+m/10);
	buf[n++]=(uint8_t)('0'+m%10);
	buf[n++]=':';
	buf[n++]=(uint8_t)('0'+s/10);
	buf[n++]=(uint8_t)('0'+s%10);
	buf[n]='\0';

	OLED_ClearRAM();
	OLED_ShowChinese(0,0,(uint8_t *)"时间设置");
	OLED_ShowChinese(0,16,(uint8_t *)"开机时间");
	OLED_ShowStr(0,32,buf,2);
	OLED_ShowChinese(0,48,g_set_menu[2]);
	OLED_RefreshRAM();
}

//语言选择页
static void Menu_DrawLang(void)
{
	uint8_t i,y;

	OLED_ClearRAM();
	OLED_ShowChinese(0,0,(uint8_t *)"语言选择");
	for(i=0;i<MENU_LANG_CNT;i++)
	{
		y = (uint8_t)(MENU_TITLE_H+i*MENU_ROW);
		if(i<MENU_LANG_CNT-1) OLED_ShowStr(0,(int16_t)y,g_lang_menu[i],2);
		else OLED_ShowChinese(0,(int16_t)y,g_lang_menu[i]);
		if(i==g_cursor) Menu_InvertRow(y);
	}
	OLED_RefreshRAM();
}

//按页面分发绘制
static void Menu_Draw(void)
{
	switch(g_page)
	{
		case MENU_PAGE_MAIN:
			Menu_DrawMain();
			break;
		case MENU_PAGE_IMU:
			Menu_DrawImu();
			break;
		case MENU_PAGE_UART:
			Menu_DrawUart();
			break;
		case MENU_PAGE_GRAY:
			Menu_DrawGray();
			break;
		case MENU_PAGE_SET:
			Menu_DrawSet();
			break;
		case MENU_PAGE_TIME:
			Menu_DrawTime();
			break;
		case MENU_PAGE_LANG:
			Menu_DrawLang();
			break;
	}
}

/* ---------------- 按键处理 ---------------- */
//PB11:光标后移
static void Menu_Next(void)
{
	if(g_page==MENU_PAGE_MAIN)
	{
		g_cursor++;
		if(g_cursor>MENU_MAIN_CNT) g_cursor=1;
	}
	else if(g_page==MENU_PAGE_SET)
	{
		g_cursor++;
		if(g_cursor>=MENU_SET_CNT) g_cursor=0;
	}
	else if(g_page==MENU_PAGE_LANG)
	{
		g_cursor++;
		if(g_cursor>=MENU_LANG_CNT) g_cursor=0;
	}
}

//PC13:进入子页/返回
static void Menu_Enter(void)
{
	switch(g_page)
	{
		case MENU_PAGE_MAIN:
			if(g_cursor==1) g_page=MENU_PAGE_IMU;
			else if(g_cursor==2) g_page=MENU_PAGE_UART;
			else if(g_cursor==3) g_page=MENU_PAGE_GRAY;
			else g_page=MENU_PAGE_SET;
			g_cursor=0;
			break;

		case MENU_PAGE_SET:
			if(g_cursor==0){ g_page=MENU_PAGE_TIME; g_cursor=0; }
			else if(g_cursor==1){ g_page=MENU_PAGE_LANG; g_cursor=g_lang; }
			else { g_page=MENU_PAGE_MAIN; g_cursor=1; }
			break;

		case MENU_PAGE_TIME:
			g_page=MENU_PAGE_SET;
			g_cursor=0;
			break;

		case MENU_PAGE_LANG:
			if(g_cursor<2) g_lang=g_cursor;
			g_page=MENU_PAGE_SET;
			g_cursor=1;
			break;

		default:		//数据页回主菜单
			g_page=MENU_PAGE_MAIN;
			g_cursor=1;
			break;
	}
}

/* ---------------- 接口 ---------------- */
void Menu_Init(void)
{
	g_page = MENU_PAGE_MAIN;
	g_cursor = 1;
	g_disp_sem = 0;
	g_live_tick = 0;
	Menu_Draw();
}

//10ms后台按键处理,只改状态并置显示信号量
void Menu_Task(void)
{
	uint8_t key;
	uint32_t now;

	key = Key_Scan();

	if(key & KEY_PB11){ Menu_Next(); g_disp_sem=1; }
	if(key & KEY_PC13){ Menu_Enter(); g_disp_sem=1; }

	//IMU/灰度/时间页:定时刷新数据
	if(g_page==MENU_PAGE_IMU || g_page==MENU_PAGE_GRAY || g_page==MENU_PAGE_TIME)
	{
		now = HAL_GetTick();
		if((now-g_live_tick)>=MENU_LIVE_MS)
		{
			g_live_tick = now;
			if(g_page==MENU_PAGE_GRAY) Sensor_Read(&g_sensor);
			g_disp_sem = 1;
		}
	}
}

//显示任务:信号量为1才刷OLED
void Menu_DispTask(void)
{
	if(g_disp_sem == 0) return;
	g_disp_sem = 0;
	Menu_Draw();
}

uint8_t Menu_GetPage(void)
{
	return g_page;
}

void Menu_SetUartLine(uint8_t *line0,uint8_t *line1)
{
	uint8_t i;
	for(i=0;i<16;i++) g_uart0[i] = (line0!=0) ? line0[i] : ' ';
	for(i=0;i<16;i++) g_uart1[i] = (line1!=0) ? line1[i] : ' ';
	g_uart0[16] = '\0';
	g_uart1[16] = '\0';
	g_disp_sem = 1;
}

void Menu_SetYaw(float yaw)
{
	g_yaw = yaw;
}

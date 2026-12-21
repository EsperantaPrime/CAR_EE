//控制层:OLED多级菜单,纯应用层,只调oled/key/sensor,不改驱动
#include "menu.h"
#include "oled.h"
#include "key.h"
#include "sensor.h"
#include "task.h"	//灰度页显示当前过线计数
#include "imu.h"	//角度帧计数,调试IMU实际帧率

#define MENU_ROW		16		//每项16行,字库只有16x16一种字号
#define MENU_MAIN_CNT	4		//主菜单选项数,不含标题
#define MENU_SET_CNT	3		//系统设置项数
#define MENU_LANG_CNT	3		//语言选择项数(Chinese/English/返回)
#define MENU_LIVE_MS	200		//实时页面刷新间隔ms
#define MENU_TITLE_H	16		//标题占16行
#define MENU_ROWS		3		//标题下可显示3项

//主菜单项
static uint8_t *const g_main_menu[MENU_MAIN_CNT + 1] =
{
	(uint8_t *)"主菜单",
	(uint8_t *)"IMU数据",
	(uint8_t *)"串口消息",
	(uint8_t *)"灰度数据",
	(uint8_t *)"系统设置",
};
//IMU项
static uint8_t *const g_IMU_menu[MENU_SET_CNT - 2] =
{
	(uint8_t *)"> 返回",
};
//串口消息项
static uint8_t *const g_UART_menu[MENU_SET_CNT - 2] =
{
	(uint8_t *)"> 返回",
};
//灰度数据项
static uint8_t *const g_sensor_menu[MENU_SET_CNT - 2] =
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

static uint8_t g_page;			//当前页面
static uint8_t g_cursor;		//主菜单1..4,设置页0..2
static uint8_t g_disp_sem;		//显示信号量:1=后台数据/按键变了,通知显示任务刷新
static uint32_t g_live_tick;	//实时页面上次刷新时刻
static Sensor_Data g_sensor;	//灰度页数据     

//串口页两行,等待usart模块填充
static uint8_t g_uart0[17] = "waiting...";
static uint8_t g_uart1[17] = "\0";

//IMU加速度占位值,以后由imu.c替换
static float g_yaw;			//航向角(Yaw)
static uint8_t g_lang;			//语言选择:0=Chinese,1=English
static uint8_t g_imu_fps;		//IMU角度帧实测速率(帧/秒),主菜单标题行最右显示
static uint16_t g_fps_last;		//上次统计时的角度帧计数
static uint32_t g_fps_tick;		//帧率统计上次时刻
static uint16_t g_raw_fps;		//IMU串口原始字节速率(字节/秒),IMU页显示
static uint16_t g_raw_last;		//上次统计时的原始字节计数
static uint16_t g_type_cnt[4];	//临时调试:每秒AA/CC/DD/坏帧计数
static uint16_t g_type_last[4];	//上次统计时各类型计数

//整行反白:16像素正好两页,按整字节取反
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


//把放大10倍的整数格式化成"12.3",6x8一行放得下
static void Menu_Fmt1(int16_t v,uint8_t *buf)
{
	uint8_t n=0,t=0,neg=0;
	uint8_t tmp[6];
	int16_t a,whole;
	uint8_t frac;

	a = v;
	if(a<0){ neg=1; a=(int16_t)(-a); }
	whole = (int16_t)(a/10);			//整数部分
	frac = (uint8_t)(a%10);			//小数部分
	if(neg) buf[n++]='-';
	if(whole==0) buf[n++]='0';
	while(whole>0){ tmp[t++]=(uint8_t)(whole%10+'0'); whole/=10; }
	while(t>0) buf[n++]=tmp[--t];
	buf[n++]='.';
	buf[n++]=(uint8_t)(frac+'0');
	buf[n]='\0';
}

//主菜单标题行最右显示IMU角度帧实测速率,如F100=100帧/秒
static void Menu_ShowFps(void)
{
	uint8_t buf[6];
	uint8_t v = g_imu_fps;

	buf[0] = 'F';
	buf[1] = (uint8_t)('0' + v/100); v %= 100;
	buf[2] = (uint8_t)('0' + v/10);  v %= 10;
	buf[3] = (uint8_t)('0' + v);
	buf[4] = '\0';
	OLED_ShowStr(100,0,buf,1);
}

//主菜单:[0]标题固定,[1..4]选项滚动,窗口3行
static void Menu_DrawMain(void)
{
	uint8_t i,idx,y;
	uint8_t top = (uint8_t)(((g_cursor-1)/MENU_ROWS)*MENU_ROWS + 1);

	OLED_ClearRAM();
	OLED_ShowChinese(0,0,g_main_menu[0]);		//标题固定第0行
	//标题行右侧小字显示实时Yaw(放大10倍),整车跑动时也能看角度环响应
	{
		uint8_t ybuf[16];
		int16_t yv = (int16_t)(g_yaw*10.0f);
		Menu_Fmt1(yv,ybuf);
		OLED_ShowStr(52,0,(uint8_t *)"Y",1);
		OLED_ShowStr(58,0,ybuf,1);
	}
	Menu_ShowFps();		//标题行最右显示IMU实测帧率
	for(i=0;i<MENU_ROWS;i++)
	{
		idx = (uint8_t)(top+i);
		if(idx>MENU_MAIN_CNT) break;			//选项最大编号4
		y = (uint8_t)(MENU_TITLE_H+i*MENU_ROW);
		OLED_ShowChinese(0,(int16_t)y,g_main_menu[idx]);
		if(idx==g_cursor) Menu_InvertRow(y);	//高亮用总编号idx
	}
	OLED_RefreshRAM();
}

//主菜单Yaw局部刷新:只重画标题行右侧并刷page0,约12ms,不打断控制环
static void Menu_RefreshYaw(void)
{
	uint8_t ybuf[16];
	int16_t yv;
	uint8_t i;

	for(i=52;i<SCREEN_COLUMN;i++) ScreenBuffer[0][i] = 0;	//清标题右侧page0
	yv = (int16_t)(g_yaw*10.0f);
	Menu_Fmt1(yv,ybuf);
	OLED_ShowStr(52,0,(uint8_t *)"Y",1);
	OLED_ShowStr(58,0,ybuf,1);
	Menu_ShowFps();
	OLED_RefreshPage(0);
}
//IMU页:只显示航向角(Yaw)
static void Menu_DrawImu(void)
{
	uint8_t buf[24];
	int16_t t;

	OLED_ClearRAM();
	OLED_ShowChinese(0,0,(uint8_t *)"航向角");
	//调试:标题行右侧显示原始字节速率Rxxxx和角度帧率Axxx
	{
		uint8_t rb[8];
		uint16_t rv = g_raw_fps;
		uint8_t av = g_imu_fps;
		if(rv>9999) rv=9999;
		rb[0]='R';
		rb[1]=(uint8_t)('0'+rv/1000);
		rb[2]=(uint8_t)('0'+(rv/100)%10);
		rb[3]=(uint8_t)('0'+(rv/10)%10);
		rb[4]=(uint8_t)('0'+rv%10);
		rb[5]='\0';
		OLED_ShowStr(54,0,rb,1);
		rb[0]='A';
		rb[1]=(uint8_t)('0'+av/100); av%=100;
		rb[2]=(uint8_t)('0'+av/10); av%=10;
		rb[3]=(uint8_t)('0'+av);
		rb[4]='\0';
		OLED_ShowStr(88,0,rb,1);
	}
	//临时调试:y=16显示G(AA角速度)/C(CC加速度)/Q(DD四元数)帧率
	//y=40显示B(BB角度)帧率/X(校验失败+未知类型)帧率,单位帧/秒
	{
		uint8_t b2[24];
		uint16_t v;
		b2[0]='G'; v = g_type_cnt[0]; if(v>999) v=999;
		b2[1]=(uint8_t)('0'+v/100); v%=100;
		b2[2]=(uint8_t)('0'+v/10); b2[3]=(uint8_t)('0'+v%10);
		b2[4]=' '; b2[5]='C'; v = g_type_cnt[1]; if(v>999) v=999;
		b2[6]=(uint8_t)('0'+v/100); v%=100;
		b2[7]=(uint8_t)('0'+v/10); b2[8]=(uint8_t)('0'+v%10);
		b2[9]=' '; b2[10]='Q'; v = g_type_cnt[2]; if(v>999) v=999;
		b2[11]=(uint8_t)('0'+v/100); v%=100;
		b2[12]=(uint8_t)('0'+v/10); b2[13]=(uint8_t)('0'+v%10);
		b2[14]='\0';
		OLED_ShowStr(0,16,b2,1);

		b2[0]='B'; v = g_imu_fps; if(v>999) v=999;
		b2[1]=(uint8_t)('0'+v/100); v%=100;
		b2[2]=(uint8_t)('0'+v/10); b2[3]=(uint8_t)('0'+v%10);
		b2[4]=' '; b2[5]='X'; v = g_type_cnt[3]; if(v>999) v=999;
		b2[6]=(uint8_t)('0'+v/100); v%=100;
		b2[7]=(uint8_t)('0'+v/10); b2[8]=(uint8_t)('0'+v%10);
		b2[9]='\0';
		OLED_ShowStr(0,40,b2,1);
	}
	t = (int16_t)(g_yaw*10.0f);			//放大10倍,保留1位小数
	Menu_Fmt1(t,buf);
	OLED_ShowStr(0,24,(uint8_t *)buf,2);
	OLED_ShowChinese(0,48,g_IMU_menu[0]);
	OLED_RefreshRAM();
}

//串口页:标题16+消息16x2+返回16=64行
static void Menu_DrawUart(void)
{
	OLED_ClearRAM();
	OLED_ShowChinese(0,0,(uint8_t *)"串口消息");
	OLED_ShowStr(0,16,g_uart0,2);
	OLED_ShowStr(0,32,g_uart1,2);
	OLED_ShowChinese(0,48,g_UART_menu[0]);
	OLED_RefreshRAM();
}

//灰度页:标题16+11位二进制16+position/count小字8+F过线计数8+返回16=64行
static void Menu_DrawGray(void)
{
	uint8_t buf[24],i,n;
	uint8_t tmp[6];
	int16_t v;
	uint16_t fl;
	uint8_t cnt;

	OLED_ClearRAM();
	OLED_ShowChinese(0,0,(uint8_t *)"灰度数据");	//标题固定
	for(i=0;i<SENSOR_COUNT;i++)
		buf[i] = (g_sensor.mask & (1u<<i)) ? '1' : '0';	//bit0最左..bit10最右
	buf[SENSOR_COUNT] = '\0';
	OLED_ShowStr(0,16,buf,2);

	//第二行小字:P=position(负左正右),C=压线路数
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

	//第三行小字:当前过线计数F(停下车后看是否被误计数跳段)
	fl = flag_times;
	n = 0;
	buf[n++] = 'F'; buf[n++] = ':';
	i = 0;
	do { tmp[i++] = (uint8_t)('0' + fl%10); fl /= 10; }while(fl && i < 6);
	while(i > 0) buf[n++] = tmp[--i];
	buf[n] = '\0';
	OLED_ShowStr(0,40,buf,1);

	OLED_ShowChinese(0,48,g_sensor_menu[0]);	//返回,数组只有1项
	OLED_RefreshRAM();
}

//系统设置页:标题16+3项16=64行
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


//时间设置页:统计开机时长 时:分:秒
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
	OLED_ShowChinese(0,48,g_set_menu[2]);	//> 返回
	OLED_RefreshRAM();
}

//语言选择页:Chinese/English选项骨架,选中后记下语言,暂不折算全部菜单文字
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

//按页面分发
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

//PB11:主菜单1..4循环,设置页0..2循环,数据页不响应
static void Menu_Next(void)
{
	if(g_page==MENU_PAGE_MAIN)
	{
		g_cursor++;
		if(g_cursor>MENU_MAIN_CNT) g_cursor=1;	//回绕到1,不是0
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

//PC13:进入子页或返回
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

		default:								//数据页一律回主菜单
			g_page=MENU_PAGE_MAIN;
			g_cursor=1;
			break;
	}
}

void Menu_Init(void)
{
	g_page = MENU_PAGE_MAIN;
	g_cursor = 1;
	g_disp_sem = 0;
	g_live_tick = 0;
	g_imu_fps = 0;
	g_fps_tick = HAL_GetTick();
	g_fps_last = g_imu_angle_frames;
	g_raw_fps = 0;
	g_raw_last = g_imu_raw_bytes;
	g_type_last[0]=g_type_last[1]=g_type_last[2]=g_type_last[3]=0;
	Menu_Draw();		//上电初始化直接画一屏,运行后由显示任务按信号量刷新
}

//10ms调用:后台按键处理,只改菜单状态/数据并置显示信号量,不直接刷OLED
void Menu_Task(void)
{
	uint8_t key;
	uint32_t now;

	key = Key_Scan();

	if(key & KEY_PB11){ Menu_Next(); g_disp_sem=1; }
	if(key & KEY_PC13){ Menu_Enter(); g_disp_sem=1; }

	//每秒统计一次IMU角度帧数,反映实际输出速率(理论100帧/秒)
	now = HAL_GetTick();
	if((now-g_fps_tick)>=1000)
	{
		g_fps_tick = now;
		g_imu_fps = (uint8_t)(g_imu_angle_frames - g_fps_last);
		g_fps_last = g_imu_angle_frames;
		g_raw_fps = (uint16_t)(g_imu_raw_bytes - g_raw_last);
		g_raw_last = g_imu_raw_bytes;
		{
			uint16_t c0 = g_imu_cnt_gyro, c1 = g_imu_cnt_accel;
			uint16_t c2 = g_imu_cnt_quat, c3 = g_imu_cnt_bad;
			g_type_cnt[0]=(uint16_t)(c0-g_type_last[0]); g_type_last[0]=c0;
			g_type_cnt[1]=(uint16_t)(c1-g_type_last[1]); g_type_last[1]=c1;
			g_type_cnt[2]=(uint16_t)(c2-g_type_last[2]); g_type_last[2]=c2;
			g_type_cnt[3]=(uint16_t)(c3-g_type_last[3]); g_type_last[3]=c3;
		}
	}

	//主菜单页:定时局部刷Yaw小字,只刷page0不打断控制环
	if(g_page==MENU_PAGE_MAIN)
	{
		now = HAL_GetTick();
		if((now-g_live_tick)>=MENU_LIVE_MS)
		{
			g_live_tick = now;
			Menu_RefreshYaw();
		}
	}
	//IMU和灰度页需要定时刷新数据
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

//显示任务:由调度器周期调用,信号量为1才刷OLED并清0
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
	g_yaw = yaw;				//只更新数据,刷屏交给200ms定时
}

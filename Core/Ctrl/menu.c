//控制层:OLED多级菜单,只调oled/key/sensor,不改驱动
#include "menu.h"
#include "oled.h"
#include "key.h"
#include "sensor.h"
#include "task.h"
#include "control.h"
#include "sys.h"

/* ---------------- 菜单项 ---------------- */
static uint8_t *const main_menu_items[MENU_MAIN_COUNT + 1] =
{
	(uint8_t *)"主菜单",
	(uint8_t *)"IMU数据",
	(uint8_t *)"串口消息",
	(uint8_t *)"灰度数据",
	(uint8_t *)"系统设置",
	(uint8_t *)"调试模式",
};

static uint8_t *const imu_menu_items[MENU_SET_COUNT - 2] =
{
	(uint8_t *)"> 返回",
};

static uint8_t *const uart_menu_items[MENU_SET_COUNT - 2] =
{
	(uint8_t *)"> 返回",
};

static uint8_t *const sensor_menu_items[MENU_SET_COUNT - 2] =
{
	(uint8_t *)"> 返回",
};

static uint8_t *const settings_menu_items[MENU_SET_COUNT] =
{
	(uint8_t *)"时间设置",
	(uint8_t *)"语言选择",
	(uint8_t *)"> 返回",
};

static uint8_t *const language_menu_items[MENU_LANGUAGE_COUNT] =
{
	(uint8_t *)"Chinese",
	(uint8_t *)"English",
	(uint8_t *)"> 返回",
};

static uint8_t *const debug_menu_items[MENU_SET_COUNT - 2] =
{
	(uint8_t *)"> 返回",
};

/* ---------------- 变量 ---------------- */
static uint8_t current_page;							//当前页面
static uint8_t cursor_index;							//光标位置
static uint8_t display_pending;							//显示信号量,1=待刷新
static uint32_t live_refresh_tick;						//实时页面上次刷新时刻
static Sensor_Data sensor_view;							//灰度页数据

static uint8_t uart_line_primary[17] = "None";	//串口页第1行
static uint8_t uart_line_secondary[17] = "\0";			//串口页第2行

static float imu_yaw_angle;		//航向角,度
static uint8_t language_setting;	//0=Chinese,1=English

/* ---------------- 绘制辅助 ---------------- */
//整行反白
static void Menu_InvertRow(uint8_t row_y)
{
	uint8_t page_index = (uint8_t)(row_y/8);
	uint8_t column_index;
	for(column_index=0;column_index<SCREEN_COLUMN;column_index++)
	{
		ScreenBuffer[page_index][column_index] ^= 0xFF;
		ScreenBuffer[page_index+1][column_index] ^= 0xFF;
	}
}

//整数格式化为"12.3"(入参放大10倍)
//ai提供补丁
static void Menu_Fmt1(int16_t scaled_value,uint8_t *text_buffer)
{
	uint8_t write_index=0,digit_index=0,negative_flag=0;
	uint8_t digit_buffer[6];
	int16_t absolute_value,integer_part;
	uint8_t fraction_part;

	absolute_value = scaled_value;
	if(absolute_value<0){ negative_flag=1; absolute_value=(int16_t)(-absolute_value); }
	integer_part = (int16_t)(absolute_value/10);
	fraction_part = (uint8_t)(absolute_value%10);
	if(negative_flag) text_buffer[write_index++]='-';
	if(integer_part==0) text_buffer[write_index++]='0';
	while(integer_part>0){ digit_buffer[digit_index++]=(uint8_t)(integer_part%10+'0'); integer_part/=10; }
	while(digit_index>0) text_buffer[write_index++]=digit_buffer[--digit_index];
	text_buffer[write_index++]='.';
	text_buffer[write_index++]=(uint8_t)(fraction_part+'0');
	text_buffer[write_index]='\0';
}

/* ---------------- 页面绘制 ---------------- */
//主菜单:标题固定,选项滚动3行
static void Menu_DrawMain(void)
{
	uint8_t row_index,item_index,row_y;
	uint8_t scroll_top = (uint8_t)(((cursor_index-1)/MENU_VISIBLE_ROWS)*MENU_VISIBLE_ROWS + 1);

	OLED_ClearRAM();
	OLED_ShowChinese(0,0,main_menu_items[0]);
	for(row_index=0;row_index<MENU_VISIBLE_ROWS;row_index++)
	{
		item_index = (uint8_t)(scroll_top+row_index);
		if(item_index>MENU_MAIN_COUNT) break;
		row_y = (uint8_t)(MENU_TITLE_HEIGHT+row_index*MENU_ROW_HEIGHT);
		OLED_ShowChinese(0,(int16_t)row_y,main_menu_items[item_index]);
		if(item_index==cursor_index) Menu_InvertRow(row_y);
	}
	OLED_RefreshRAM();
}

//IMU页:显示Yaw
static void Menu_DrawImu(void)
{
	uint8_t text_buffer[24];
	int16_t scaled_yaw;

	OLED_ClearRAM();
	OLED_ShowChinese(0,0,(uint8_t *)"航向角");
	scaled_yaw = (int16_t)(imu_yaw_angle*10.0f);
	Menu_Fmt1(scaled_yaw,text_buffer);
	OLED_ShowStr(0,24,(uint8_t *)text_buffer,2);
	OLED_ShowChinese(0,48,imu_menu_items[0]);
	OLED_RefreshRAM();
}

//串口页:标题+两行消息+返回
static void Menu_DrawUart(void)
{
	OLED_ClearRAM();
	OLED_ShowChinese(0,0,(uint8_t *)"串口消息");
	OLED_ShowStr(0,16,uart_line_primary,2);
	OLED_ShowStr(0,32,uart_line_secondary,2);
	OLED_ShowChinese(0,48,uart_menu_items[0]);
	OLED_RefreshRAM();
}

//灰度页:11位状态+P/C+F/O/C
//ai提供补丁，暂未阅读
static void Menu_DrawGray(void)
{
	uint8_t text_buffer[24],index,write_index;
	uint8_t digit_buffer[6];
	int16_t number_value;
	uint16_t flag_number;
	uint8_t line_count;

	OLED_ClearRAM();
	OLED_ShowChinese(0,0,(uint8_t *)"灰度数据");
	for(index=0;index<SENSOR_CHANNEL_COUNT;index++)
		text_buffer[index] = (sensor_view.channel_mask & (1u<<index)) ? '1' : '0';
	text_buffer[SENSOR_CHANNEL_COUNT] = '\0';
	OLED_ShowStr(0,16,text_buffer,2);

	//P:weighted_position(负左正右) C:压线路数
	write_index = 0;
	text_buffer[write_index++] = 'P'; text_buffer[write_index++] = ':';
	number_value = sensor_view.weighted_position;
	if(number_value < 0){ text_buffer[write_index++] = '-'; number_value = (int16_t)(-number_value); }
	index = 0;
	do { digit_buffer[index++] = (uint8_t)('0' + number_value%10); number_value /= 10; }while(number_value && index < 6);
	while(index > 0) text_buffer[write_index++] = digit_buffer[--index];
	text_buffer[write_index++] = ' '; text_buffer[write_index++] = 'C'; text_buffer[write_index++] = ':';
	line_count = sensor_view.active_count;
	if(line_count >= 10){ text_buffer[write_index++] = (uint8_t)('0' + line_count/10); line_count %= 10; }
	text_buffer[write_index++] = (uint8_t)('0' + line_count);
	text_buffer[write_index] = '\0';
	OLED_ShowStr(0,32,text_buffer,1);

	//F:过线计数 O:角度环差速 C:循迹修正
	flag_number = crossing_count;
	write_index = 0;
	text_buffer[write_index++] = 'F'; text_buffer[write_index++] = ':';
	index = 0;
	do { digit_buffer[index++] = (uint8_t)('0' + flag_number%10); flag_number /= 10; }while(flag_number && index < 6);
	while(index > 0) text_buffer[write_index++] = digit_buffer[--index];
	text_buffer[write_index++] = ' '; text_buffer[write_index++] = 'O'; text_buffer[write_index++] = ':';
	number_value = Control_GetOffset();
	if(number_value < 0){ text_buffer[write_index++] = '-'; number_value = (int16_t)(-number_value); }
	index = 0;
	do { digit_buffer[index++] = (uint8_t)('0' + number_value%10); number_value /= 10; }while(number_value && index < 6);
	while(index > 0) text_buffer[write_index++] = digit_buffer[--index];
	text_buffer[write_index++] = ' '; text_buffer[write_index++] = 'C'; text_buffer[write_index++] = ':';
	number_value = Control_GetCorrect();
	if(number_value < 0){ text_buffer[write_index++] = '-'; number_value = (int16_t)(-number_value); }
	index = 0;
	do { digit_buffer[index++] = (uint8_t)('0' + number_value%10); number_value /= 10; }while(number_value && index < 6);
	while(index > 0) text_buffer[write_index++] = digit_buffer[--index];
	text_buffer[write_index] = '\0';
	OLED_ShowStr(0,40,text_buffer,1);

	OLED_ShowChinese(0,48,sensor_menu_items[0]);
	OLED_RefreshRAM();
}

//调试页:显示速度环目标与实际
static void Menu_DrawDebug(void)
{
	uint8_t text_buffer[12];

	OLED_ClearRAM();
	OLED_ShowChinese(0,0,(uint8_t *)"调试模式");
	OLED_ShowChinese(0,16,(uint8_t *)"目标");
	Menu_Fmt1((int16_t)(Control_GetTargetLeft()*10.0f),text_buffer);
	OLED_ShowStr(32,16,text_buffer,2);
	OLED_ShowChinese(0,32,(uint8_t *)"实际");
	Menu_Fmt1((int16_t)(Control_GetActualLeft()*10.0f),text_buffer);
	OLED_ShowStr(32,32,text_buffer,2);
	OLED_ShowChinese(0,48,debug_menu_items[0]);
	OLED_RefreshRAM();
}

//系统设置页
static void Menu_DrawSet(void)
{
	uint8_t item_index,row_y;

	OLED_ClearRAM();
	OLED_ShowChinese(0,0,(uint8_t *)"系统设置");
	for(item_index=0;item_index<MENU_SET_COUNT;item_index++)
	{
		row_y = (uint8_t)(MENU_TITLE_HEIGHT+item_index*MENU_ROW_HEIGHT);
		OLED_ShowChinese(0,(int16_t)row_y,settings_menu_items[item_index]);
		if(item_index==cursor_index) Menu_InvertRow(row_y);
	}
	OLED_RefreshRAM();
}

//时间设置页:显示开机时长
static void Menu_DrawTime(void)
{
	uint8_t text_buffer[12];
	uint32_t total_seconds = HAL_GetTick()/1000;
	uint32_t hours_value = total_seconds/3600;
	uint8_t minutes_value = (uint8_t)((total_seconds%3600)/60);
	uint8_t seconds_value = (uint8_t)(total_seconds%60);
	uint8_t write_index=0;

	if(hours_value>99) hours_value=99;
	text_buffer[write_index++]=(uint8_t)('0'+hours_value/10);
	text_buffer[write_index++]=(uint8_t)('0'+hours_value%10);
	text_buffer[write_index++]=':';
	text_buffer[write_index++]=(uint8_t)('0'+minutes_value/10);
	text_buffer[write_index++]=(uint8_t)('0'+minutes_value%10);
	text_buffer[write_index++]=':';
	text_buffer[write_index++]=(uint8_t)('0'+seconds_value/10);
	text_buffer[write_index++]=(uint8_t)('0'+seconds_value%10);
	text_buffer[write_index]='\0';

	OLED_ClearRAM();
	OLED_ShowChinese(0,0,(uint8_t *)"时间设置");
	OLED_ShowChinese(0,16,(uint8_t *)"开机时间");
	OLED_ShowStr(0,32,text_buffer,2);
	OLED_ShowChinese(0,48,settings_menu_items[2]);
	OLED_RefreshRAM();
}

//语言选择页
static void Menu_DrawLang(void)
{
	uint8_t item_index,row_y;

	OLED_ClearRAM();
	OLED_ShowChinese(0,0,(uint8_t *)"语言选择");
	for(item_index=0;item_index<MENU_LANGUAGE_COUNT;item_index++)
	{
		row_y = (uint8_t)(MENU_TITLE_HEIGHT+item_index*MENU_ROW_HEIGHT);
		if(item_index<MENU_LANGUAGE_COUNT-1) OLED_ShowStr(0,(int16_t)row_y,language_menu_items[item_index],2);
		else OLED_ShowChinese(0,(int16_t)row_y,language_menu_items[item_index]);
		if(item_index==cursor_index) Menu_InvertRow(row_y);
	}
	OLED_RefreshRAM();
}

//按页面分发绘制
static void Menu_Draw(void)
{
	switch(current_page)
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
		case MENU_PAGE_DEBUG:
			Menu_DrawDebug();
			break;
	}
}

/* ---------------- 按键处理 ---------------- */
//PB11:光标后移
static void Menu_Next(void)
{
	if(current_page==MENU_PAGE_MAIN)
	{
		cursor_index++;
		if(cursor_index>MENU_MAIN_COUNT) cursor_index=1;
	}
	else if(current_page==MENU_PAGE_SET)
	{
		cursor_index++;
		if(cursor_index>=MENU_SET_COUNT) cursor_index=0;
	}
	else if(current_page==MENU_PAGE_LANG)
	{
		cursor_index++;
		if(cursor_index>=MENU_LANGUAGE_COUNT) cursor_index=0;
	}
}

//PC13:进入子页/返回
static void Menu_Enter(void)
{
	switch(current_page)
	{
		case MENU_PAGE_MAIN:
			if(cursor_index==1) current_page=MENU_PAGE_IMU;
			else if(cursor_index==2) current_page=MENU_PAGE_UART;
			else if(cursor_index==3) current_page=MENU_PAGE_GRAY;
			else if(cursor_index==4) current_page=MENU_PAGE_SET;
			else
			{
				current_page=MENU_PAGE_DEBUG;
				Control_SetDebug(1);
				Control_Stop();
				g_eSysFlagManage=SYS_STA_DEBUG;
			}
			cursor_index=0;
			break;

		case MENU_PAGE_DEBUG:
			Control_SetDebug(0);
			Control_Stop();
			g_eSysFlagManage=SYS_STA_RUN;
			current_page=MENU_PAGE_MAIN;
			cursor_index=5;
			break;

		case MENU_PAGE_SET:
			if(cursor_index==0){ current_page=MENU_PAGE_TIME; cursor_index=0; }
			else if(cursor_index==1){ current_page=MENU_PAGE_LANG; cursor_index=language_setting; }
			else { current_page=MENU_PAGE_MAIN; cursor_index=1; }
			break;

		case MENU_PAGE_TIME:
			current_page=MENU_PAGE_SET;
			cursor_index=0;
			break;

		case MENU_PAGE_LANG:
			if(cursor_index<2) language_setting=cursor_index;
			current_page=MENU_PAGE_SET;
			cursor_index=1;
			break;

		default:		//数据页回主菜单
			current_page=MENU_PAGE_MAIN;
			cursor_index=1;
			break;
	}
}

/* ---------------- 接口 ---------------- */
void Menu_Init(void)
{
	current_page = MENU_PAGE_MAIN;
	cursor_index = 1;
	display_pending = 0;
	live_refresh_tick = 0;
	Menu_Draw();
}

//10ms后台按键处理,只改状态并置显示信号量
void Menu_Task(void)
{
	uint8_t key_code;
	uint32_t current_tick;

	key_code = Key_Scan();

	if(key_code & KEY_PB11){ Menu_Next(); display_pending=1; }
	if(key_code & KEY_PC13){ Menu_Enter(); display_pending=1; }

	//IMU/灰度/时间页:定时刷新数据
	if(current_page==MENU_PAGE_IMU || current_page==MENU_PAGE_GRAY || current_page==MENU_PAGE_TIME || current_page==MENU_PAGE_DEBUG)
	{
		current_tick = HAL_GetTick();
		if((current_tick-live_refresh_tick)>=MENU_LIVE_REFRESH_INTERVAL)
		{
			live_refresh_tick = current_tick;
			if(current_page==MENU_PAGE_GRAY) Sensor_Read(&sensor_view);
			display_pending = 1;
		}
	}
}

//显示任务:信号量为1才刷OLED
void Menu_DispTask(void)
{
	if(display_pending == 0) return;
	display_pending = 0;
	Menu_Draw();
}

uint8_t Menu_GetPage(void)
{
	return current_page;
}

void Menu_SetUartLine(uint8_t *primary_line,uint8_t *secondary_line)
{
	uint8_t index;
	for(index=0;index<16;index++) uart_line_primary[index] = (primary_line!=0) ? primary_line[index] : ' ';
	for(index=0;index<16;index++) uart_line_secondary[index] = (secondary_line!=0) ? secondary_line[index] : ' ';
	uart_line_primary[16] = '\0';
	uart_line_secondary[16] = '\0';
	display_pending = 1;
}

void Menu_SetYaw(float yaw_angle)
{
	imu_yaw_angle = yaw_angle;
}

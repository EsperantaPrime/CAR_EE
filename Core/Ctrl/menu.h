//控制层:OLED多级菜单,状态机管页面,光标管选项
#ifndef __MENU_H
#define __MENU_H

#include "main.h"

/* ---------------- 宏定义 ---------------- */
#define MENU_PAGE_MAIN		0	//主菜单
#define MENU_PAGE_IMU		1	//IMU数据
#define MENU_PAGE_UART		2	//串口消息
#define MENU_PAGE_GRAY		3	//灰度数据
#define MENU_PAGE_SET		4	//系统设置
#define MENU_PAGE_TIME		5	//时间设置
#define MENU_PAGE_LANG		6	//语言选择

/* ---------------- 函数 ---------------- */
void Menu_Init(void);
void Menu_Task(void);			//10ms后台按键处理
void Menu_DispTask(void);		//显示任务:信号量置位才刷OLED
uint8_t Menu_GetPage(void);
void Menu_SetUartLine(uint8_t *primary_line,uint8_t *secondary_line);
void Menu_SetYaw(float yaw_angle);

#endif

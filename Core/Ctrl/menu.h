//控制层:OLED多级菜单,状态机管页面,光标管选项
#ifndef __MENU_H
#define __MENU_H

#include "main.h"

//菜单页面编号
#define MENU_PAGE_MAIN		0	//主菜单
#define MENU_PAGE_IMU		1	//IMU数据
#define MENU_PAGE_UART		2	//串口消息
#define MENU_PAGE_GRAY		3	//灰度数据
#define MENU_PAGE_SET		4	//系统设置
#define MENU_PAGE_TIME		5	//时间设置
#define MENU_PAGE_LANG		6	//语言选择

void Menu_Init(void);
void Menu_Task(void);
uint8_t Menu_GetPage(void);
void Menu_SetUartLine(uint8_t *line0,uint8_t *line1);
void Menu_SetYaw(float yaw);
void Menu_SetAccel(float z);	//设置z轴加速度,单位m/s2

#endif

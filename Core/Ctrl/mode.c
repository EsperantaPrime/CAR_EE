//控制层:路段模式管理,根据过线边沿切换直线/弧段
#include "mode.h"

uint16_t flag_times;		//过线次数,初值1=起点直线段
uint8_t last_flag;		//上次是否压线,用于边沿检测

//初始化:起点在直线段
void Mode_Init(void)
{
	flag_times = 1;
	last_flag = 0;
}

//边沿检测:压线状态跳变一次就计一次
void Mode_Update(uint8_t present)
{
	if(present!=last_flag)
	{
		flag_times++;
		last_flag = present;
	}
}

//读取当前路段:奇数直线,偶数弧段
Mode_t Mode_Get(void)
{
	if(flag_times%2==1) return MODE_STRAIGHT;
	else return MODE_CURVE;
}

//调试用:读当前过线计数
uint16_t Mode_GetFlag(void)
{
	return flag_times;
}

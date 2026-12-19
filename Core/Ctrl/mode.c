//控制层:路段模式管理,根据过线边沿切换直线/弧段
#include "mode.h"

uint16_t flag_times;		//过线次数,初值1=起点直线段
uint8_t last_flag;		//上次是否压线,用于边沿检测
static uint8_t chg_cnt;		//状态变化连续计数,用于消抖
static uint8_t ignore_edge;	//1=起点压线,离开起点线的首个边沿不算过线

//初始化:起点在直线段
void Mode_Init(void)
{
	flag_times = 1;
	last_flag = 0;
	chg_cnt = 0;
	ignore_edge = 0;
}

//发车时同步基准:当前压线状态只作起点,不算一次过线
void Mode_Sync(uint8_t present)
{
	last_flag = present;
	chg_cnt = 0;
	ignore_edge = (present != 0) ? 1 : 0;	//起点压线:离开那一下不计
}

//边沿检测:压线状态连续2拍(20ms)与基准不同才计一次过线,防上电/噪声误触发
void Mode_Update(uint8_t present)
{
	if(present != last_flag)
	{
		chg_cnt++;
		if(chg_cnt >= 2)
		{
			if(ignore_edge)
			{
				ignore_edge = 0;	//忽略起点压线离开的首个边沿
			}
			else
			{
				flag_times++;
			}
			last_flag = present;
			chg_cnt = 0;
		}
	}
	else
	{
		chg_cnt = 0;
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

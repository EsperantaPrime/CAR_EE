//驱动层:VOFA+ FireWater发送,只格式化不认识具体数据
#include "vofa.h"
#include "serial.h"

//发送8通道浮点,逗号分隔回车结尾,VOFA自动分列
void VOFA_Send(float c1,float c2,float c3,float c4,float c5,float c6,float c7,float c8)
{
	Serial_Printf("%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f\n",c1,c2,c3,c4,c5,c6,c7,c8);
}

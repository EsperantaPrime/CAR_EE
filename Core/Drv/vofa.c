//驱动层:VOFA+ FireWater发送,只格式化不认识具体数据
#include "vofa.h"
#include "serial.h"

//把无符号整数拼进缓冲区(不用printf,避免链接浮点printf库)
static char *VOFA_PutUint(char *p,uint32_t v)
{
	char tmp[10];
	uint8_t i=0;
	do
	{
		tmp[i++]=(char)('0'+v%10);
		v/=10;
	}while(v);
	while(i>0) *p++=tmp[--i];
	return p;
}

//把一个浮点数按两位小数拼进缓冲区(放大100倍四舍五入,不用%f)
static char *VOFA_PutFloat2(char *p,float v)
{
	int32_t x;
	if(v<0.0f){ *p++='-'; v=-v; }
	if(v>20000.0f) v=20000.0f;
	x=(int32_t)(v*100.0f+0.5f);
	p=VOFA_PutUint(p,(uint32_t)(x/100));
	*p++='.';
	*p++=(char)('0'+(x%100)/10);
	*p++=(char)('0'+x%10);
	return p;
}

//发送8通道浮点,逗号分隔换行结尾,VOFA自动分列
void VOFA_Send(float c1,float c2,float c3,float c4,float c5,float c6,float c7,float c8)
{
	float c[8];
	char buf[96];
	char *p=buf;
	uint8_t i;

	c[0]=c1;c[1]=c2;c[2]=c3;c[3]=c4;
	c[4]=c5;c[5]=c6;c[6]=c7;c[7]=c8;
	for(i=0;i<8;i++)
	{
		p=VOFA_PutFloat2(p,c[i]);
		*p++=(i==7)?'\n':',';
	}
	*p='\0';
	Serial_SendString(buf);
}

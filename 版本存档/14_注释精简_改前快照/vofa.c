//驱动层:VOFA+ FireWater发送,不依赖printf
//28号ai新加，未研读
#include "vofa.h"
#include "serial.h"

//无符号整数转字符串
static char *VOFA_PutUint(char *write_pointer,uint32_t number_value)
{
	char digit_buffer[10];
	uint8_t index=0;
	do
	{
		digit_buffer[index++]=(char)('0'+number_value%10);
		number_value/=10;
	}while(number_value);
	while(index>0) *write_pointer++=digit_buffer[--index];
	return write_pointer;
}

//浮点数保留2位小数
static char *VOFA_PutFloat2(char *write_pointer,float number_value)
{
	int32_t scaled_value;
	if(number_value<0.0f){ *write_pointer++='-'; number_value=-number_value; }
	if(number_value>20000.0f) number_value=20000.0f;
	scaled_value=(int32_t)(number_value*100.0f+0.5f);
	write_pointer=VOFA_PutUint(write_pointer,(uint32_t)(scaled_value/100));
	*write_pointer++='.';
	*write_pointer++=(char)('0'+(scaled_value%100)/10);
	*write_pointer++=(char)('0'+scaled_value%10);
	return write_pointer;
}

//发送8通道浮点,逗号分隔,换行结尾
void VOFA_Send(float channel_1,float channel_2,float channel_3,float channel_4,float channel_5,float channel_6,float channel_7,float channel_8)
{
	float channel_values[8];
	char text_buffer[96];
	char *write_pointer=text_buffer;
	uint8_t index;

	channel_values[0]=channel_1;channel_values[1]=channel_2;channel_values[2]=channel_3;channel_values[3]=channel_4;
	channel_values[4]=channel_5;channel_values[5]=channel_6;channel_values[6]=channel_7;channel_values[7]=channel_8;
	for(index=0;index<8;index++)
	{
		write_pointer=VOFA_PutFloat2(write_pointer,channel_values[index]);
		*write_pointer++=(index==7)?'\n':',';
	}
	*write_pointer='\0';
	Serial_SendString(text_buffer);
}

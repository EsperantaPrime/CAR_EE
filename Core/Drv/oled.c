//OLED显示驱动:硬件I2C1,显存缓冲架构,0.96寸128x64
#include "oled.h"
#include "oledfont.h"
#include "cnfont.h"

uint8_t ScreenBuffer[SCREEN_PAGE_NUM][SCREEN_COLUMN];

//底层写一个字节:addr=0x00命令,0x40数据
static void I2C_WriteByte(uint8_t addr,uint8_t data)
{
	HAL_I2C_Mem_Write(&hi2c1,OLED_ADDRESS,addr,I2C_MEMADD_SIZE_8BIT,&data,1,10);
}
void WriteCmd(uint8_t cmd){ I2C_WriteByte(0x00,cmd); }
void WriteDat(uint8_t dat){ I2C_WriteByte(0x40,dat); }

//清显存
void OLED_ClearRAM(void)
{
	uint8_t m,n;
	for(m=0;m<8;m++)
		for(n=0;n<128;n++)
			ScreenBuffer[m][n]=0x00;
}
//刷屏:整屏1024字节,按页一次连写128字节(逐字节写一屏要100ms+,连写约25ms)
void OLED_RefreshRAM(void)
{
	uint8_t m;
	for(m=0;m<8;m++)
	{
		WriteCmd(0xb0+m);WriteCmd(0x00);WriteCmd(0x10);
		HAL_I2C_Mem_Write(&hi2c1,OLED_ADDRESS,0x40,I2C_MEMADD_SIZE_8BIT,&ScreenBuffer[m][0],SCREEN_COLUMN,50);
	}
}

//只刷一页(page0~7):128字节,约12ms@100kHz,主菜单局部刷Yaw不打断控制环
void OLED_RefreshPage(uint8_t page)
{
	if(page >= SCREEN_PAGE_NUM) return;
	WriteCmd(0xb0+page);WriteCmd(0x00);WriteCmd(0x10);
	HAL_I2C_Mem_Write(&hi2c1,OLED_ADDRESS,0x40,I2C_MEMADD_SIZE_8BIT,&ScreenBuffer[page][0],SCREEN_COLUMN,50);
}
//初始化SSD1306
void OLED_Init(void)
{
	HAL_Delay(200);
	WriteCmd(0xAE);WriteCmd(0x20);WriteCmd(0x10);
	WriteCmd(0xb0);WriteCmd(0xc8);WriteCmd(0x00);
	WriteCmd(0x10);WriteCmd(0x40);WriteCmd(0x81);
	WriteCmd(0xff);WriteCmd(0xa1);WriteCmd(0xa6);
	WriteCmd(0xa8);WriteCmd(0x3F);
	WriteCmd(0xa4);WriteCmd(0xd3);WriteCmd(0x00);
	WriteCmd(0xd5);WriteCmd(0xf0);WriteCmd(0xd9);
	WriteCmd(0x22);WriteCmd(0xda);WriteCmd(0x12);
	WriteCmd(0xdb);WriteCmd(0x20);WriteCmd(0x8d);
	WriteCmd(0x14);WriteCmd(0xaf);
	OLED_ClearRAM();
	OLED_RefreshRAM();
}
//画点:x为0~127,y为0~63
void OLED_SetPixel(int16_t x,int16_t y,uint8_t set_pixel)
{
	if(x>=0 && x<SCREEN_COLUMN && y>=0 && y<SCREEN_ROW)
	{
		if(set_pixel) ScreenBuffer[y/8][x]|=(0x01<<(y%8));
		else ScreenBuffer[y/8][x]&=~(0x01<<(y%8));
	}
}
//字符串:x,y为像素坐标,TextSize=1为6x8,2为8x16,不自动刷屏
void OLED_ShowStr(int16_t x,int16_t y,uint8_t ch[],uint8_t TextSize)
{
	int16_t c;
	uint8_t j=0,m,n,i;
	if(ch==0) return;
	while(ch[j]!='\0')
	{
		c=ch[j]-32;
		if(c<0) break;
		if(x>=125 || (127-x<6))
		{
			x=0;y+=8;
			if(63-y<8) break;
		}
		if(TextSize==1)
		{
			for(m=0;m<6;m++)
				for(n=0;n<8;n++)
					OLED_SetPixel((int16_t)(x+m),(int16_t)(y+n),(asc2_0806[c][m]>>n)&0x01);
			x+=6;
		}
		else
		{
			for(m=0;m<2;m++)
				for(n=0;n<8;n++)
					for(i=0;i<8;i++)
						OLED_SetPixel((int16_t)(x+n),(int16_t)(y+i+m*8),(asc2_1608[c][n+m*8]>>i)&0x01);
			x+=8;
		}
		j++;
	}
}
//中文字符串:x,y为像素坐标,中英文混排,按GBK内码查字库,不折行,放不下就截断
void OLED_ShowChinese(int16_t x,int16_t y,uint8_t *ch)
{
	uint16_t i;
	int16_t len=0;
	uint8_t m,n,j,found;
	uint8_t one[2];
	if(ch==0) return;
	while(ch[len]!='\0')
	{
		//ASCII走8x16西文字模,一个占8像素,与16像素汉字同高
		if(ch[len]<0x80)
		{
			if(127-x<8) break;
			one[0]=ch[len];one[1]='\0';
			OLED_ShowStr(x,y,one,2);
			x+=8;len++;
			continue;
		}
		//一个汉字16像素,剩余宽度不够就停,不换行,避免压到下一行
		if(127-x<16) break;
		found=0;
		for(i=0;i<sizeof(F16x16_CN)/sizeof(GB2312_CN);i++)
		{
			if(F16x16_CN[i].index[0]==ch[len] && F16x16_CN[i].index[1]==ch[len+1])
			{
				for(m=0;m<2;m++)
					for(n=0;n<16;n++)
						for(j=0;j<8;j++)
							OLED_SetPixel((int16_t)(x+n),(int16_t)(y+j+m*8),(F16x16_CN[i].encoder[n+m*16]>>j)&0x01);
				x+=16;
				len+=2;
				found=1;
				break;
			}
		}
		if(found==0) len++;
	}
}



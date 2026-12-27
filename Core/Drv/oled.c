//驱动层:OLED显示,I2C1,128x64,显存缓冲
#include "oled.h"
#include "oledfont.h"
#include "cnfont.h"

uint8_t ScreenBuffer[SCREEN_PAGE_NUM][SCREEN_COLUMN];	//显存

//写1字节:addr=0x00命令,0x40数据
static void I2C_WriteByte(uint8_t addr,uint8_t data)
{
	HAL_I2C_Mem_Write(&hi2c1,OLED_ADDRESS,addr,I2C_MEMADD_SIZE_8BIT,&data,1,10);
}

static void WriteCmd(uint8_t cmd){ I2C_WriteByte(0x00,cmd); }

//清显存
void OLED_ClearRAM(void)
{
	uint8_t m,n;
	for(m=0;m<8;m++)
		for(n=0;n<128;n++)
			ScreenBuffer[m][n]=0x00;
}

//整屏刷新,按页连写
void OLED_RefreshRAM(void)
{
	uint8_t m;
	for(m=0;m<8;m++)
	{
		WriteCmd(0xb0+m);WriteCmd(0x00);WriteCmd(0x10);
		HAL_I2C_Mem_Write(&hi2c1,OLED_ADDRESS,0x40,I2C_MEMADD_SIZE_8BIT,&ScreenBuffer[m][0],SCREEN_COLUMN,50);
	}
}

//刷新一页(page0~7)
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

//画点
static void OLED_SetPixel(int16_t x,int16_t y,uint8_t set_pixel)
{
	if(x>=0 && x<SCREEN_COLUMN && y>=0 && y<SCREEN_ROW)
	{
		if(set_pixel) ScreenBuffer[y/8][x]|=(0x01<<(y%8));
		else ScreenBuffer[y/8][x]&=~(0x01<<(y%8));
	}
}

//ASCII字符串,x,y像素坐标,TextSize 1=6x8 2=8x16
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

//中文/ASCII混排,按GBK内码查16x16字库,不折行
void OLED_ShowChinese(int16_t x,int16_t y,uint8_t *ch)
{
	uint16_t i;
	int16_t len=0;
	uint8_t m,n,j,found;
	uint8_t one[2];
	if(ch==0) return;
	while(ch[len]!='\0')
	{
		if(ch[len]<0x80)		//ASCII走8x16字模
		{
			if(127-x<8) break;
			one[0]=ch[len];one[1]='\0';
			OLED_ShowStr(x,y,one,2);
			x+=8;len++;
			continue;
		}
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

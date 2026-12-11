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

//开显示
void OLED_ON(void)
{
	WriteCmd(0x8D);WriteCmd(0x14);WriteCmd(0xAF);
}
//关显示
void OLED_OFF(void)
{
	WriteCmd(0x8D);WriteCmd(0x10);WriteCmd(0xAE);
}
//清屏:清显存并同步到屏,避免下一次刷屏把旧内容带回来
void OLED_CLS(void)
{
	OLED_ClearRAM();
	OLED_RefreshRAM();
}
//清显存
void OLED_ClearRAM(void)
{
	uint8_t m,n;
	for(m=0;m<8;m++)
		for(n=0;n<128;n++)
			ScreenBuffer[m][n]=0x00;
}
//刷屏:整屏1024字节,禁止在10ms控制周期内调用
void OLED_RefreshRAM(void)
{
	uint8_t m,n;
	for(m=0;m<8;m++)
	{
		WriteCmd(0xb0+m);WriteCmd(0x00);WriteCmd(0x10);
		for(n=0;n<128;n++) WriteDat(ScreenBuffer[m][n]);
	}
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
//显示浮点数:x,y起点,dec为小数位数,不补前导零,不自动刷屏
//显示浮点数:x,y起点,dec为小数位数,不补前导零,不自动刷屏
void OLED_ShowFloat(int16_t x,int16_t y,float v,uint8_t dec)
{
	uint8_t buf[24],tmp[12],n=0,t=0,i;
	uint32_t p=1,fp,q;
	int32_t ip;

	if(dec>6) dec=6;							//上限6位,10^7才会溢出uint32

	if(v<0.0f){ buf[n++]='-'; v=-v; }			//负号先出
	for(i=0;i<dec;i++) p*=10;					//p=10^dec

	ip=(int32_t)v;
	fp=(uint32_t)((v-(float)ip)*(float)p+0.5f);	//四舍五入
	if(fp>=p){ ip++; fp=0; }					//进位

	if(ip==0) tmp[t++]='0';
	while(ip>0){ tmp[t++]=(uint8_t)(ip%10+'0'); ip/=10; }
	while(t>0) buf[n++]=tmp[--t];

	if(dec>0)
	{
		buf[n++]='.';
		q=p/10;									//十分位权重10^(dec-1)
		for(i=0;i<dec;i++)
		{
			buf[n++]=(uint8_t)(fp/q+'0');
			fp%=q;
			q/=10;
		}
	}
	buf[n]='\0';
	OLED_ShowStr(x,y,buf,2);
}

//显示BMP图片
void OLED_ShowBMP(int16_t x0,int16_t y0,int16_t L,int16_t H,const uint8_t BMP[])
{
	uint8_t *p=(uint8_t *)BMP;
	int16_t x,y,i;
	for(y=y0;y<y0+H;y+=8)
		for(x=x0;x<x0+L;x++)
		{
			for(i=0;i<8;i++) OLED_SetPixel(x,(int16_t)(y+i),((*p)>>i)&0x01);
			p++;
		}
}
//反色显示
void OLED_DisplayMode(uint8_t mode){ WriteCmd(mode); }
//亮度调节0~255
void OLED_IntensityControl(uint8_t intensity)
{
	WriteCmd(0x81);WriteCmd(intensity);
}
//垂直偏移
void OLED_Shift(uint8_t shift_num)
{
	uint8_t i;
	for(i=0;i<shift_num;i++){ WriteCmd(0xd3);WriteCmd(i);HAL_Delay(10); }
}
//水平滚动
void OLED_HorizontalShift(uint8_t start_page,uint8_t end_page,uint8_t direction)
{
	WriteCmd(0x2e);
	WriteCmd(direction);WriteCmd(0x00);WriteCmd(start_page);
	WriteCmd(0x05);WriteCmd(end_page);WriteCmd(0x00);WriteCmd(0xff);
	WriteCmd(0x2f);
}

//以下为兼容旧接口的封装,内部走显存并自动刷屏,供control.c使用
//显示单个字符:sizey取8或16
void OLED_ShowChar(uint8_t x,uint8_t y,uint8_t chr,uint8_t sizey)
{
	uint8_t buf[2];
	buf[0]=chr;buf[1]='\0';
	OLED_ShowStr((int16_t)x,(int16_t)(y*8),buf,(uint8_t)(sizey==8?1:2));
	OLED_RefreshRAM();
}
//整除幂
uint32_t oled_pow(uint8_t m,uint8_t n)
{
	uint32_t result=1;
	while(n--) result*=m;
	return result;
}
//显示无符号数字
void OLED_ShowNum(uint8_t x,uint8_t y,uint32_t num,uint8_t len,uint8_t sizey)
{
	uint8_t buf[12];
	uint8_t t,temp;
	uint8_t enshow=0;
	uint8_t idx=0;
	for(t=0;t<len;t++)
	{
		temp=(uint8_t)((num/oled_pow(10,(uint8_t)(len-t-1)))%10);
		if(enshow==0 && t<(len-1))
		{
			if(temp==0){ buf[idx++]=' ';continue; }
			enshow=1;
		}
		buf[idx++]=(uint8_t)(temp+'0');
	}
	buf[idx]='\0';
	OLED_ShowStr((int16_t)x,(int16_t)(y*8),buf,(uint8_t)(sizey==8?1:2));
	OLED_RefreshRAM();
}
//显示字符串
void OLED_ShowString(uint8_t x,uint8_t y,uint8_t *chr,uint8_t sizey)
{
	OLED_ShowStr((int16_t)x,(int16_t)(y*8),chr,(uint8_t)(sizey==8?1:2));
	OLED_RefreshRAM();
}

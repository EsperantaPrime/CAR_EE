//驱动层:OLED显示,I2C1,128x64,显存缓冲
#include "oled.h"
#include "oledfont.h"
#include "cnfont.h"

uint8_t screen_buffer[SCREEN_PAGE_COUNT][SCREEN_COLUMN];	//显存

//写1字节:register_address=0x00命令,0x40数据
static void I2C_WriteByte(uint8_t register_address,uint8_t data_byte)
{
	HAL_I2C_Mem_Write(&hi2c1,OLED_ADDRESS,register_address,I2C_MEMADD_SIZE_8BIT,&data_byte,1,10);
}

static void WriteCmd(uint8_t command){ I2C_WriteByte(0x00,command); }

//清显存
void OLED_ClearRAM(void)
{
	uint8_t page_index,column_index;
	for(page_index=0;page_index<8;page_index++)
		for(column_index=0;column_index<128;column_index++)
			screen_buffer[page_index][column_index]=0x00;
}

//整屏刷新,按页连写
void OLED_RefreshRAM(void)
{
	uint8_t page_index;
	for(page_index=0;page_index<8;page_index++)
	{
		WriteCmd(0xb0+page_index);WriteCmd(0x00);WriteCmd(0x10);
		HAL_I2C_Mem_Write(&hi2c1,OLED_ADDRESS,0x40,I2C_MEMADD_SIZE_8BIT,&screen_buffer[page_index][0],SCREEN_COLUMN,50);
	}
}

//刷新一页(page0~7)
void OLED_RefreshPage(uint8_t page_index)
{
	if(page_index >= SCREEN_PAGE_COUNT) return;
	WriteCmd(0xb0+page_index);WriteCmd(0x00);WriteCmd(0x10);
	HAL_I2C_Mem_Write(&hi2c1,OLED_ADDRESS,0x40,I2C_MEMADD_SIZE_8BIT,&screen_buffer[page_index][0],SCREEN_COLUMN,50);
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
static void OLED_SetPixel(int16_t x_position,int16_t y_position,uint8_t set_pixel)
{
	if(x_position>=0 && x_position<SCREEN_COLUMN && y_position>=0 && y_position<SCREEN_ROW)
	{
		if(set_pixel) screen_buffer[y_position/8][x_position]|=(0x01<<(y_position%8));
		else screen_buffer[y_position/8][x_position]&=~(0x01<<(y_position%8));
	}
}

//ASCII字符串,x,y像素坐标,text_size 1=6x8 2=8x16
void OLED_ShowStr(int16_t x_position,int16_t y_position,uint8_t text[],uint8_t text_size)
{
	int16_t character_code;
	uint8_t text_index=0,glyph_column,glyph_row,glyph_bit;
	if(text==0) return;
	while(text[text_index]!='\0')
	{
		character_code=text[text_index]-32;
		if(character_code<0) break;
		if(x_position>=125 || (127-x_position<6))
		{
			x_position=0;y_position+=8;
			if(63-y_position<8) break;
		}
		if(text_size==1)
		{
			for(glyph_column=0;glyph_column<6;glyph_column++)
				for(glyph_row=0;glyph_row<8;glyph_row++)
					OLED_SetPixel((int16_t)(x_position+glyph_column),(int16_t)(y_position+glyph_row),(ascii_font_6x8[character_code][glyph_column]>>glyph_row)&0x01);
			x_position+=6;
		}
		else
		{
			for(glyph_column=0;glyph_column<2;glyph_column++)
				for(glyph_row=0;glyph_row<8;glyph_row++)
					for(glyph_bit=0;glyph_bit<8;glyph_bit++)
						OLED_SetPixel((int16_t)(x_position+glyph_row),(int16_t)(y_position+glyph_bit+glyph_column*8),(ascii_font_8x16[character_code][glyph_row+glyph_column*8]>>glyph_bit)&0x01);
			x_position+=8;
		}
		text_index++;
	}
}

//中文/ASCII混排,按GBK内码查16x16字库,不折行
void OLED_ShowChinese(int16_t x_position,int16_t y_position,uint8_t *text)
{
	uint16_t glyph_index;
	int16_t text_length=0;
	uint8_t glyph_page,glyph_column,glyph_bit,glyph_found;
	uint8_t single_character[2];
	if(text==0) return;
	while(text[text_length]!='\0')
	{
		if(text[text_length]<0x80)		//ASCII走8x16字模
		{
			if(127-x_position<8) break;
			single_character[0]=text[text_length];single_character[1]='\0';
			OLED_ShowStr(x_position,y_position,single_character,2);
			x_position+=8;text_length++;
			continue;
		}
		if(127-x_position<16) break;
		glyph_found=0;
		for(glyph_index=0;glyph_index<sizeof(chinese_font_16x16)/sizeof(ChineseGlyph);glyph_index++)
		{
			if(chinese_font_16x16[glyph_index].index[0]==text[text_length] && chinese_font_16x16[glyph_index].index[1]==text[text_length+1])
			{
				for(glyph_page=0;glyph_page<2;glyph_page++)
					for(glyph_column=0;glyph_column<16;glyph_column++)
						for(glyph_bit=0;glyph_bit<8;glyph_bit++)
							OLED_SetPixel((int16_t)(x_position+glyph_column),(int16_t)(y_position+glyph_bit+glyph_page*8),(chinese_font_16x16[glyph_index].encoder[glyph_column+glyph_page*16]>>glyph_bit)&0x01);
				x_position+=16;
				text_length+=2;
				glyph_found=1;
				break;
			}
		}
		if(glyph_found==0) text_length++;
	}
}

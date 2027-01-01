/*******************************************************************************
 * @file        vofa.c
 * @author      eternal_fu(实验室demo适配)
 * @version     V0.0.1
 * @brief       VOFA+收发:FireWater波形输出+上位机命令改参数
 * @attention   由参考的移植文件uart_vofa.c适配:接口/流程沿用demo,
 *              波形通道与参数映射改为本工程变量,修正命令解析越界
 *******************************************************************************/
#include "vofa.h"
#include "control.h"
#include <stdarg.h>
#include <string.h>
#include "serial.h"

/* VOFA命令处理缓冲区 */
uint8_t g_ucVofaBuf[VOFA_DATAPACK_MAXLEN];

static float vofa_get_data(uint8_t _head, uint8_t _end);
static void vofa_set_sram_data(uint8_t _head, float _data);

//无符号整数转字符串
static char *Vofa_PutUint(char *p, uint32_t v)
{
	char tmp[10];
	uint8_t i = 0;

	do
	{
		tmp[i++] = (char)('0' + v % 10);
		v /= 10;
	} while(v);
	while(i > 0) *p++ = tmp[--i];
	return p;
}

//轻量printf:仅支持普通字符与%.2f,不链接stdio浮点库(Keil评估版32KB上限)
void vofa_printf(const char *format, ...)
{
	char buf[96];
	char *p = buf;
	va_list args;
	float v;
	int32_t x;

	va_start(args, format);
	while(*format && p < buf + sizeof(buf) - 10)
	{
		if(*format == '%')
		{
			format++;
			if(*format == '.') format++;
			if(*format == '2') format++;
			if(*format == 'f')
			{
				v = (float)va_arg(args, double);
				x = (v >= 0.0f) ? (int32_t)(v * 100.0f + 0.5f) : (int32_t)(v * 100.0f - 0.5f);
				if(x < 0)
				{
					*p++ = '-';
					x = -x;
				}
				p = Vofa_PutUint(p, (uint32_t)(x / 100));
				*p++ = '.';
				*p++ = (char)('0' + (x / 10) % 10);
				*p++ = (char)('0' + x % 10);
				format++;
			}
		}
		else
		{
			*p++ = *format++;
		}
	}
	va_end(args);
	*p = '\0';
	Serial_SendString(buf);
}

//按波形组输出数据,FireWater:ch0,ch1,ch2,ch3
void vofa_draw_graphical(uint8_t _dataflag)
{
	switch(_dataflag)
	{
		/* 左轮速度环:目标,实测,比例,积分 */
		case PID_LEFT_MOTOR:
			VOFA_printf("%.2f,%.2f,%.2f,%.2f\n",
						(float)Control_GetTargetLeft(), (float)Control_GetActualLeft(),
						g_parameters.velocity_proportional_gain, g_parameters.velocity_integral_gain);
			break;
		/* 右轮速度环:目标,实测,比例,积分 */
		case PID_RIGHT_MOTOR:
			VOFA_printf("%.2f,%.2f,%.2f,%.2f\n",
						(float)Control_GetTargetRight(), (float)Control_GetActualRight(),
						g_parameters.velocity_proportional_gain, g_parameters.velocity_integral_gain);
			break;
		/* 角度环:当前航向,目标航向,角度差速,循迹修正 */
		case PID_ANGLE:
			VOFA_printf("%.2f,%.2f,%.2f,%.2f\n",
						Control_GetYaw(), Control_GetAngleTarget(),
						(float)Control_GetOffset(), (float)Control_GetCorrect());
			break;
		/* 循迹/直段:循迹修正,角度差速,左目标,右目标 */
		case PID_TURN:
			VOFA_printf("%.2f,%.2f,%.2f,%.2f\n",
						(float)Control_GetCorrect(), (float)Control_GetOffset(),
						(float)Control_GetTargetLeft(), (float)Control_GetTargetRight());
			break;
		/* 编码器统计:左轮脉冲,右轮脉冲,左右平均速度,累计里程 */
		case PID_ENCODER:
			VOFA_printf("%.2f,%.2f,%.2f,%.2f\n",
						(float)Control_GetActualLeft(), (float)Control_GetActualRight(),
						((float)Control_GetActualLeft() + (float)Control_GetActualRight()) / 2.0f,
						(float)Control_GetOdo());
			break;
		default:
			break;
	}
}

//串口逐字节喂入,收到帧尾后解析 "P1=1.23\n"
void vofa_set_data(uint8_t _rx_byte)
{
	static uint8_t end_pos = 0;			//缓冲区当前位置
	static uint8_t head_pos = 0;		//帧头位置

	g_ucVofaBuf[end_pos] = _rx_byte;

	if(_rx_byte == VOFA_DATAPACK_HEAD)			//找到帧头
	{
		head_pos = end_pos;
	}
	else if(_rx_byte == VOFA_DATAPACK_END && g_ucVofaBuf[head_pos] == VOFA_DATAPACK_HEAD)	//帧头帧尾都齐
	{
		float VofaData = vofa_get_data(head_pos, end_pos);
		vofa_set_sram_data(head_pos, VofaData);
		end_pos = 0;
		head_pos = 0;
		memset(g_ucVofaBuf, 0x00, VOFA_DATAPACK_MAXLEN);
	}

	if(++end_pos >= VOFA_DATAPACK_MAXLEN)		//超缓冲清空
	{
		end_pos = 0;
		memset(g_ucVofaBuf, 0x00, VOFA_DATAPACK_MAXLEN);
	}
}

//字符串转浮点:支持正负/整数/小数,替代atof避免链接大库
static float Vofa_ParseFloat(const char *text)
{
	float value = 0.0f, scale = 0.1f;
	uint8_t negative = 0, decimal = 0;

	if(*text == '-')
	{
		negative = 1;
		text++;
	}
	else if(*text == '+') text++;
	while(*text)
	{
		if(*text == '.')
		{
			if(decimal) break;
			decimal = 1;
		}
		else if(*text >= '0' && *text <= '9')
		{
			if(decimal == 0) value = value * 10.0f + (float)(*text - '0');
			else
			{
				value += (float)(*text - '0') * scale;
				scale *= 0.1f;
			}
		}
		else break;
		text++;
	}
	return (negative != 0) ? -value : value;
}

//取帧头与帧尾之间的数据字段转浮点
static float vofa_get_data(uint8_t _head, uint8_t _end)
{
	char _VofaData[32];
	uint8_t i, n = 0;

	for(i = _head + 1; i < _end && n < sizeof(_VofaData) - 1; i++)
		_VofaData[n++] = (char)g_ucVofaBuf[i];
	_VofaData[n] = '\0';
	return Vofa_ParseFloat(_VofaData);	//字符串转浮点
}

//拼"名字=数值"命令行,交Control_ParseParam统一改参数并存EEPROM
static void Vofa_SetParam(const char *name, float value)
{
	char line[32];
	uint8_t n = 0;
	int32_t x;

	while(*name && n < 8) line[n++] = *name++;
	line[n++] = '=';
	x = (int32_t)(value * 1000.0f + (value >= 0.0f ? 0.5f : -0.5f));
	if(x < 0)
	{
		line[n++] = '-';
		x = -x;
	}
	n = (uint8_t)(Vofa_PutUint(&line[n], (uint32_t)(x / 1000)) - line);
	line[n++] = '.';
	line[n++] = (char)('0' + (x / 100) % 10);
	line[n++] = (char)('0' + (x / 10) % 10);
	line[n++] = (char)('0' + x % 10);
	line[n] = '\0';
	Control_ParseParam(line);
}

//命令写入SRAM参数,掉电丢失;格式 "P1=1.23\n" 数据号2字节
static void vofa_set_sram_data(uint8_t _head, float _data)
{
	uint8_t _id_pos1, _id_pos2;			//数据号第1位P/I/D/T,第2位1/2

	if(_head < 2) return;
	_id_pos1 = _head - 2;
	_id_pos2 = _head - 1;

	//角度环[1]
	if(g_ucVofaBuf[_id_pos1] == 'P' && g_ucVofaBuf[_id_pos2] == '1')
	{
		g_parameters.angle_proportional_gain = _data;
	}
	else if(g_ucVofaBuf[_id_pos1] == 'D' && g_ucVofaBuf[_id_pos2] == '1')
	{
		g_parameters.angle_derivative_gain = _data;
	}
	else if(g_ucVofaBuf[_id_pos1] == 'T' && g_ucVofaBuf[_id_pos2] == '1')
	{
		Control_SetAngle(_data);		//目标航向角
	}
	//速度环[2],左右轮共用参数
	else if(g_ucVofaBuf[_id_pos1] == 'P' && g_ucVofaBuf[_id_pos2] == '2')
	{
		Vofa_SetParam("S_KP", _data);		//同步到原PID并存EEPROM
	}
	else if(g_ucVofaBuf[_id_pos1] == 'I' && g_ucVofaBuf[_id_pos2] == '2')
	{
		Vofa_SetParam("S_KI", _data);
	}
	else if(g_ucVofaBuf[_id_pos1] == 'D' && g_ucVofaBuf[_id_pos2] == '2')
	{
		Vofa_SetParam("S_KD", _data);
	}
	else if(g_ucVofaBuf[_id_pos1] == 'T' && g_ucVofaBuf[_id_pos2] == '2')
	{
		Control_SetTarget((int16_t)_data, (int16_t)_data);	//左右同速目标
	}
}

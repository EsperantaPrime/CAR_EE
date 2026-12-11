//硬件层:12路红外循迹传感器,GPIO输入
#include "sensor.h"

typedef struct
{
	GPIO_TypeDef* port;
	uint16_t pin;
} Sensor_Pin;


static const Sensor_Pin s_pin[SENSOR_COUNT] =
{
	{GPIOB,GPIO_PIN_10}, //0  编号14
	{GPIOA,GPIO_PIN_8},  //1  编号13
	{GPIOB,GPIO_PIN_1},  //2  编号12
	{GPIOA,GPIO_PIN_11}, //3  编号11
	{GPIOB,GPIO_PIN_0},  //4  编号10
	{GPIOA,GPIO_PIN_12}, //5  编号9
	{GPIOA,GPIO_PIN_5},  //6  编号8
	{GPIOA,GPIO_PIN_15}, //7  编号7
	{GPIOA,GPIO_PIN_4},  //8  编号6
	{GPIOB,GPIO_PIN_3},  //9  编号5
	{GPIOB,GPIO_PIN_4},  //10 编号4
	{GPIOB,GPIO_PIN_5},  //11 编号3
};

static const int16_t k_sensor_pos[SENSOR_COUNT] =
{
	-5500,-4500,-3500,-2500,-1500,-500,
	500,1500,2500,3500,4500,5500
};

void Sensor_Init(void)
{
	//接口初始化在main.c中完成,此处不再重复
}

//读取12路并计算加权位置
void Sensor_Read(Sensor_Data *data)
{
	uint8_t i;
	uint16_t mask = 0;    //位图,bit0=第0路,bit11=第11路
	int32_t weight = 0;   //加权累加,用32位有符号防溢出
	uint8_t count = 0;    //压线路数

	if(data == 0) return;

	for(i = 0;i < SENSOR_COUNT;i++)
	{
		if(HAL_GPIO_ReadPin(s_pin[i].port,s_pin[i].pin) == SENSOR_ACTIVE)
		{
			mask |= (uint16_t)(1u << i);
			weight += k_sensor_pos[i];
			count++;
		}
	}

	data->mask = mask;
	data->count = count;
	data->present = count > 0 ? 1 : 0;
	data->position = count > 0 ? (int16_t)(weight / count) : 0;
}

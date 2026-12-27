//驱动层:12路红外循迹传感器,GPIO输入
#include "sensor.h"

typedef struct
{
	GPIO_TypeDef* port;
	uint16_t pin;
} Sensor_Pin;

//引脚表:索引0最左..11最右{原编号}
static const Sensor_Pin s_pin[SENSOR_COUNT] =
{
	{GPIOB,GPIO_PIN_10},	//0(14)
	{GPIOA,GPIO_PIN_8},		//1(13)
	{GPIOB,GPIO_PIN_1},		//2(12)
	{GPIOA,GPIO_PIN_11},	//3(11)
	{GPIOB,GPIO_PIN_0},		//4(10)
	{GPIOA,GPIO_PIN_12},	//5(9)
	{GPIOA,GPIO_PIN_5},		//6(8)
	{GPIOA,GPIO_PIN_15},	//7(7)
	{GPIOA,GPIO_PIN_4},		//8(6)
	{GPIOB,GPIO_PIN_3},		//9(5)
	{GPIOB,GPIO_PIN_4},		//10(4)
	{GPIOB,GPIO_PIN_5},		//11(3)
};

//各路位置权重
static const int16_t k_sensor_pos[SENSOR_COUNT] =
{
	-5500,-4500,-3500,-2500,-1500,-500,
	500,1500,2500,3500,4500,5500
};

//采样12路并算加权位置
void Sensor_Read(Sensor_Data *data)
{
	uint8_t i;
	uint16_t mask = 0;
	int32_t weight = 0;
	uint8_t count = 0;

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

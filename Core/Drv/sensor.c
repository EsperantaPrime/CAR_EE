//驱动层:11路红外循迹传感器,GPIO输入
#include "sensor.h"

typedef struct
{
	GPIO_TypeDef* port;
	uint16_t pin;
} Sensor_Pin;

//引脚表:索引0最左..10最右{原编号}
static const Sensor_Pin sensor_pin_table[SENSOR_CHANNEL_COUNT] =
{
	{GPIOA,GPIO_PIN_8},		//0(13)
	{GPIOB,GPIO_PIN_1},		//1(12)
	{GPIOA,GPIO_PIN_11},	//2(11)
	{GPIOB,GPIO_PIN_0},		//3(10)
	{GPIOA,GPIO_PIN_12},	//4(9)
	{GPIOA,GPIO_PIN_5},		//5(8)
	{GPIOA,GPIO_PIN_15},	//6(7)
	{GPIOA,GPIO_PIN_4},		//7(6)
	{GPIOB,GPIO_PIN_3},		//8(5)
	{GPIOB,GPIO_PIN_4},		//9(4)
	{GPIOB,GPIO_PIN_5},		//10(3)
};

//各路位置权重
static const int16_t sensor_position_weights[SENSOR_CHANNEL_COUNT] =
{
	-12000,-7500,-6000,-4250,-2000,0,
	2000,4250,7500,8000,12000
};

//采样11路并算加权位置
void Sensor_Read(Sensor_Data *data)
{
	uint8_t channel_index;
	uint16_t channel_mask = 0;
	int32_t weight_sum = 0;
	uint8_t active_count = 0;

	if(data == 0) return;

	for(channel_index = 0;channel_index < SENSOR_CHANNEL_COUNT;channel_index++)
	{
		if(HAL_GPIO_ReadPin(sensor_pin_table[channel_index].port,sensor_pin_table[channel_index].pin) == SENSOR_ACTIVE_LEVEL)
		{
			channel_mask |= (uint16_t)(1u << channel_index);
			weight_sum += sensor_position_weights[channel_index];
			active_count++;
		}
	}

	data->channel_mask = channel_mask;
	data->active_count = active_count;
	data->line_present = active_count > 0 ? 1 : 0;
	data->weighted_position = active_count > 0 ? (int16_t)(weight_sum / active_count) : 0;
}

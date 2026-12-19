//硬件层:11路红外循迹传感器(最左一路故障已剔除),GPIO输入
#include "sensor.h"

typedef struct
{
	GPIO_TypeDef* port;
	uint16_t pin;
} Sensor_Pin;


static const Sensor_Pin s_pin[SENSOR_COUNT] =
{
	{GPIOA,GPIO_PIN_8},  //0 编号13(原左2)
	{GPIOB,GPIO_PIN_1},  //1 编号12
	{GPIOA,GPIO_PIN_11}, //2 编号11
	{GPIOB,GPIO_PIN_0},  //3 编号10
	{GPIOA,GPIO_PIN_12}, //4 编号9
	{GPIOA,GPIO_PIN_5},  //5 编号8
	{GPIOA,GPIO_PIN_15}, //6 编号7
	{GPIOA,GPIO_PIN_4},  //7 编号6
	{GPIOB,GPIO_PIN_3},  //8 编号5
	{GPIOB,GPIO_PIN_4},  //9 编号4
	{GPIOB,GPIO_PIN_5},  //10 编号3(最右)
};

static const int16_t k_sensor_pos[SENSOR_COUNT] =
{
	-4500,-3500,-2500,-1500,-500,
	500,1500,2500,3500,4500,5500
};

//读取11路并计算加权位置(原最左一路已剔除)
void Sensor_Read(Sensor_Data *data)
{
	uint8_t i;
	uint16_t mask = 0;    //位图,bit0=最左有效路..bit10=最右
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

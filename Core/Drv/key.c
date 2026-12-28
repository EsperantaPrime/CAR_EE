//驱动层:按键输入,PB11与PC13
#include "key.h"

typedef struct
{
	uint8_t pin_state;			//空闲电平
	uint8_t last_pin_state;		//上次采样电平
	uint8_t debounce_count;		//消抖计数
	uint8_t trigger_flag;		//已触发标志
} Key_t;

static Key_t g_key_pb11;		//PB11
static Key_t g_key_pc13;		//PC13

//读引脚电平
static uint8_t Key_ReadState(GPIO_TypeDef *port,uint16_t pin)
{
	return HAL_GPIO_ReadPin(port,pin) == GPIO_PIN_SET ? 1 : 0;
}

//初始化按键,记录上电空闲电平
void Key_Init(void)
{
	HAL_Delay(50);
	g_key_pb11.pin_state = Key_ReadState(GPIOB,GPIO_PIN_11);
	g_key_pb11.last_pin_state = g_key_pb11.pin_state;
	g_key_pb11.debounce_count = 0;
	g_key_pb11.trigger_flag = 0;

	g_key_pc13.pin_state = Key_ReadState(GPIOC,GPIO_PIN_13);
	g_key_pc13.last_pin_state = g_key_pc13.pin_state;
	g_key_pc13.debounce_count = 0;
	g_key_pc13.trigger_flag = 0;
}

//单键扫描:消抖后新按下返回1
static uint8_t Key_ScanOneKey(Key_t *key_data,GPIO_TypeDef *port,uint16_t pin)
{
	uint8_t current_state = Key_ReadState(port,pin);
	uint8_t result = 0;

	if(current_state == key_data->last_pin_state)
	{
		if(key_data->debounce_count < KEY_DEBOUNCE_COUNT)
		{
			key_data->debounce_count++;
		}
	}
	else
	{
		key_data->debounce_count = 0;
		key_data->last_pin_state = current_state;
	}

	if(current_state != key_data->pin_state && key_data->debounce_count >= KEY_DEBOUNCE_COUNT)
	{
		if(key_data->trigger_flag == 0)
		{
			key_data->trigger_flag = 1;
			result = 1;
		}
	}
	else
	{
		key_data->trigger_flag = 0;
	}
	return result;
}

//扫描两个按键
uint8_t Key_Scan(void)
{
	uint8_t result = 0;

	if(Key_ScanOneKey(&g_key_pb11,GPIOB,GPIO_PIN_11)) result |= KEY_PB11;
	if(Key_ScanOneKey(&g_key_pc13,GPIOC,GPIO_PIN_13)) result |= KEY_PC13;
	return result;
}

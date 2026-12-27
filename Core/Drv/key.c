//驱动层:按键输入,PB11与PC13
#include "key.h"

typedef struct
{
	uint8_t state;		//空闲电平
	uint8_t last_state;	//上次采样电平
	uint8_t count;		//消抖计数
	uint8_t proc_flag;	//已触发标志
} Key_t;

static Key_t g_key1;	//PB11
static Key_t g_key2;	//PC13

//读引脚电平
static uint8_t Key_ReadState(GPIO_TypeDef *port,uint16_t pin)
{
	return HAL_GPIO_ReadPin(port,pin) == GPIO_PIN_SET ? 1 : 0;
}

//初始化按键,记录上电空闲电平
void Key_Init(void)
{
	HAL_Delay(50);
	g_key1.state = Key_ReadState(GPIOB,GPIO_PIN_11);
	g_key1.last_state = g_key1.state;
	g_key1.count = 0;
	g_key1.proc_flag = 0;

	g_key2.state = Key_ReadState(GPIOC,GPIO_PIN_13);
	g_key2.last_state = g_key2.state;
	g_key2.count = 0;
	g_key2.proc_flag = 0;
}

//单键扫描:消抖后新按下返回1
static uint8_t Key_ScanOneKey(Key_t *key,GPIO_TypeDef *port,uint16_t pin)
{
	uint8_t act_state = Key_ReadState(port,pin);
	uint8_t ret = 0;

	if(act_state == key->last_state)
	{
		if(key->count < KEY_TIMES)
		{
			key->count++;
		}
	}
	else
	{
		key->count = 0;
		key->last_state = act_state;
	}

	if(act_state != key->state && key->count >= KEY_TIMES)
	{
		if(key->proc_flag == 0)
		{
			key->proc_flag = 1;
			ret = 1;
		}
	}
	else
	{
		key->proc_flag = 0;
	}
	return ret;
}

//扫描两个按键
uint8_t Key_Scan(void)
{
	uint8_t ret = 0;

	if(Key_ScanOneKey(&g_key1,GPIOB,GPIO_PIN_11)) ret |= KEY_PB11;
	if(Key_ScanOneKey(&g_key2,GPIOC,GPIO_PIN_13)) ret |= KEY_PC13;
	return ret;
}

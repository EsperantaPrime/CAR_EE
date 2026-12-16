//硬件层:按键输入,PB11与PC13
#include "key.h"

typedef struct
{
	uint8_t state;		//采样空闲电平
	uint8_t last_state;	//上次采样电平
	uint8_t count;		//按键计数,用于消抖
	uint8_t proc_flag;	//已触发标志位
}Key_t;

static Key_t g_key1;	//PB11
static Key_t g_key2;	//PC13

static uint8_t Key_ReadState(GPIO_TypeDef *port,uint16_t pin)
{
	return HAL_GPIO_ReadPin(port,pin) == GPIO_PIN_SET ? 1 : 0;
}

void Key_Init(void)
{
	HAL_Delay(50);		//上电等电平稳定,避免把上电瞬间低电平记成空闲态
	g_key1.state = Key_ReadState(GPIOB,GPIO_PIN_11);
	g_key1.last_state = g_key1.state;
	g_key1.count = 0;
	g_key1.proc_flag = 0;

	g_key2.state = Key_ReadState(GPIOC,GPIO_PIN_13);
	g_key2.last_state = g_key2.state;
	g_key2.count = 0;
	g_key2.proc_flag = 0;
}

static uint8_t Key_ScanOneKey(Key_t *key,GPIO_TypeDef *port,uint16_t pin)
{
	uint8_t act_state = Key_ReadState(port,pin);
	uint8_t ret = 0;	//这一轮扫描,这个键有没有产生一次新的按下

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

//扫描两个按键,返回新按下的位掩码
uint8_t Key_Scan(void)
{
	uint8_t ret = 0;	//位掩码,哪些键本轮被按下了

	if(Key_ScanOneKey(&g_key1,GPIOB,GPIO_PIN_11)) ret |= KEY_PB11;
	if(Key_ScanOneKey(&g_key2,GPIOC,GPIO_PIN_13)) ret |= KEY_PC13;
	return ret;
}

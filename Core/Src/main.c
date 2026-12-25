/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "i2c.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "control.h"
#include "menu.h"
#include "serial.h"
#include "imu.h"
#include "task.h"
#include "vofa.h"
#include "mode.h"
#include "oled.h"
#include "encoder.h"
#include "motor.h"
#include "key.h"


/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define MAIN_DEBUG_OLED		1	//1=绕开菜单,OLED实时显示调试数据;0=原菜单模式
#define ENCODER_TEST		1	//1=编码器测试模式(电机刹车,OLED显示编码器计数/原始电平)
#define MOTOR_TEST		0	//1=电机+编码器联合测试(开环PWM);0=速度环闭环调试

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
#if !(MAIN_DEBUG_OLED && (ENCODER_TEST || MOTOR_TEST))
static uint32_t s_vofa_ms = 0;		//VOFA发送节拍
#if !MAIN_DEBUG_OLED
static uint8_t s_uart_show[2][17] = {"waiting...","\0"};
static void Main_UartShow(void)
{
	uint8_t buf[SERIAL_ROW_LENGTH];
	uint8_t i,n;

	if(!Serial_GetPacket((char *)buf)) return;
	Control_ParseParam((char *)buf);	//参数命令先解析,普通文本会被忽略
	for(i=0;i<17;i++) s_uart_show[1][i]=s_uart_show[0][i];
	for(n=0;n<16 && buf[n]!='\0';n++) s_uart_show[0][n]=buf[n];
	for(;n<16;n++) s_uart_show[0][n]=' ';
	s_uart_show[0][16]='\0';
	Menu_SetUartLine(s_uart_show[0],s_uart_show[1]);
}
#endif
//VOFA调试输出:50ms一帧,组装数据后交vofa发送
static void Main_VofaShow(void)
{
	if(HAL_GetTick()-s_vofa_ms < 50) return;
	s_vofa_ms = HAL_GetTick();
	VOFA_Send(IMU_GetYaw(),Control_GetAngleTarget(),
	          Control_GetTargetLeft(),Control_GetTargetRight(),
	          Control_GetActualLeft(),Control_GetActualRight(),
	          Mode_GetFlag(),Mode_Get());
}
#endif

#if MAIN_DEBUG_OLED
//调试显示:有符号整数转字符(不用printf,避免链接大体积格式化库)
static char *Dbg_PutInt(char *p,int32_t v)
{
	char tmp[11];
	uint8_t n = 0;
	uint32_t u;

	if(v < 0){ *p++='-'; u = (uint32_t)(-v); }
	else u = (uint32_t)v;
	do
	{
		tmp[n++] = (char)('0' + u%10);
		u /= 10;
	}while(u);
	while(n > 0) *p++ = tmp[--n];
	return p;
}

static char *Dbg_PutStr(char *p,const char *s)
{
	while(*s) *p++ = *s++;
	return p;
}

#if ENCODER_TEST
//编码器测试:不跑任务/控制,电机刹车;OLED显示100ms/1s脉冲计数与PA0/PA1/PA6/PA7原始电平
static void Main_EncoderTest(void)
{
	static uint32_t t_ms = 0;
	static uint32_t t_1s = 0;
	static int32_t acc_l = 0,acc_r = 0;
	static int32_t sum1s_l = 0,sum1s_r = 0;
	static int32_t show1s_l = 0,show1s_r = 0;
	int32_t cnt_l,cnt_r;
	uint8_t bits,i;
	char buf[24];
	char *p;

	Motor_SetPWM(0,0);		//电机保持刹车

	cnt_l = Encoder_ReadClear(left);
	cnt_r = Encoder_ReadClear(right);
	acc_l += cnt_l;
	acc_r += cnt_r;

	if(HAL_GetTick() - t_ms < 100) return;
	t_ms = HAL_GetTick();
	sum1s_l += acc_l;
	sum1s_r += acc_r;

	if(HAL_GetTick() - t_1s >= 1000)
	{
		t_1s = HAL_GetTick();
		show1s_l = sum1s_l;
		show1s_r = sum1s_r;
		sum1s_l = 0;
		sum1s_r = 0;
	}

	//A/B相原始电平:PA0/PA1(TIM2),PA6/PA7(TIM3)
	bits = (uint8_t)((HAL_GPIO_ReadPin(GPIOA,GPIO_PIN_0)==GPIO_PIN_SET)<<3
	               | (HAL_GPIO_ReadPin(GPIOA,GPIO_PIN_1)==GPIO_PIN_SET)<<2
	               | (HAL_GPIO_ReadPin(GPIOA,GPIO_PIN_6)==GPIO_PIN_SET)<<1
	               | (HAL_GPIO_ReadPin(GPIOA,GPIO_PIN_7)==GPIO_PIN_SET));

	OLED_ClearRAM();

	p = buf;
	p = Dbg_PutStr(p,"ENC TEST 100ms");
	*p = '\0';
	OLED_ShowStr(0,0,(uint8_t *)buf,2);

	p = buf;
	p = Dbg_PutStr(p,"L ");
	p = Dbg_PutInt(p,acc_l);
	p = Dbg_PutStr(p,"  R ");
	p = Dbg_PutInt(p,acc_r);
	*p = '\0';
	OLED_ShowStr(0,16,(uint8_t *)buf,2);

	p = buf;
	p = Dbg_PutStr(p,"1s L");
	p = Dbg_PutInt(p,show1s_l);
	p = Dbg_PutStr(p," R");
	p = Dbg_PutInt(p,show1s_r);
	*p = '\0';
	OLED_ShowStr(0,32,(uint8_t *)buf,2);

	p = buf;
	p = Dbg_PutStr(p,"PA0,1,6,7 ");
	for(i=0;i<4;i++) *p++ = (char)('0' + ((bits>>(3-i)) & 1));
	*p = '\0';
	OLED_ShowStr(0,48,(uint8_t *)buf,2);

	OLED_RefreshRAM();

	acc_l = 0;
	acc_r = 0;
}
#elif MOTOR_TEST
//电机+编码器联合测试:开环PWM驱动两轮,同时读编码器;PB11步进PWM(0~900循环),PC13换向
static void Main_MotorTest(void)
{
	static uint32_t t_ms = 0;
	static uint32_t t_1s = 0;
	static int32_t acc_l = 0,acc_r = 0;
	static int32_t sum1s_l = 0,sum1s_r = 0;
	static int32_t show1s_l = 0,show1s_r = 0;
	static int16_t s_pwm = 0;		//开环PWM幅值,默认0(安全),按PB11每次+100:100..900->0
	static int8_t s_dir = 1;		//1=正转,-1=反转,按PC13翻转
	int16_t raw_l,raw_r;
	uint8_t key;
	char buf[24];
	char *p;

	key = Key_Scan();
	if(key & KEY_PB11)				//PWM步进:0->100->...->900->0
	{
		s_pwm += 100;
		if(s_pwm >= 1000) s_pwm = 0;
	}
	if(key & KEY_PC13) s_dir = (int8_t)(-s_dir);	//换向

	Motor_SetPWM((int16_t)(s_dir * s_pwm),(int16_t)(s_dir * s_pwm));

	raw_l = Encoder_ReadClear(left);
	raw_r = Encoder_ReadClear(right);
	acc_l += raw_l;
	acc_r += raw_r;

	if(HAL_GetTick() - t_ms < 100) return;
	t_ms = HAL_GetTick();
	sum1s_l += acc_l;
	sum1s_r += acc_r;

	if(HAL_GetTick() - t_1s >= 1000)
	{
		t_1s = HAL_GetTick();
		show1s_l = sum1s_l;
		show1s_r = sum1s_r;
		sum1s_l = 0;
		sum1s_r = 0;
	}

	OLED_ClearRAM();

	p = buf;
	p = Dbg_PutStr(p,"MOTOR ENC TEST");
	*p = '\0';
	OLED_ShowStr(0,0,(uint8_t *)buf,2);

	p = buf;
	p = Dbg_PutStr(p,"PWM ");
	p = Dbg_PutInt(p,(int32_t)(s_dir * s_pwm));
	p = Dbg_PutStr(p,"  D");
	*p++ = (char)(s_dir > 0 ? '+' : '-');
	*p = '\0';
	OLED_ShowStr(0,16,(uint8_t *)buf,2);

	p = buf;
	p = Dbg_PutStr(p,"L ");
	p = Dbg_PutInt(p,acc_l);
	p = Dbg_PutStr(p,"  R ");
	p = Dbg_PutInt(p,acc_r);
	*p = '\0';
	OLED_ShowStr(0,32,(uint8_t *)buf,2);

	p = buf;
	p = Dbg_PutStr(p,"1s L");
	p = Dbg_PutInt(p,show1s_l);
	p = Dbg_PutStr(p," R");
	p = Dbg_PutInt(p,show1s_r);
	*p = '\0';
	OLED_ShowStr(0,48,(uint8_t *)buf,2);

	OLED_RefreshRAM();

	acc_l = 0;
	acc_r = 0;
}
#else
//OLED实时显示:目标/实测/速度环PWM/过线计数与路段,yaw,200ms刷新
static void Main_DebugShow(void)
{
	static uint32_t s_dbg_ms = 0;
	char buf[24];
	char *p;

	if(HAL_GetTick() - s_dbg_ms < 200) return;
	s_dbg_ms = HAL_GetTick();

	OLED_ClearRAM();

	p = buf;
	p = Dbg_PutStr(p,"Tg ");
	p = Dbg_PutInt(p,Control_GetPidTargetLeft());
	*p++ = ',';
	p = Dbg_PutInt(p,Control_GetPidTargetRight());
	*p = '\0';
	OLED_ShowStr(0,0,(uint8_t *)buf,2);

	p = buf;
	p = Dbg_PutStr(p,"Act ");
	p = Dbg_PutInt(p,Control_GetActualLeft());
	*p++ = ',';
	p = Dbg_PutInt(p,Control_GetActualRight());
	*p = '\0';
	OLED_ShowStr(0,16,(uint8_t *)buf,2);

	p = buf;
	p = Dbg_PutStr(p,"Pwm ");
	p = Dbg_PutInt(p,Control_GetPwmLeft());
	*p++ = ',';
	p = Dbg_PutInt(p,Control_GetPwmRight());
	*p = '\0';
	OLED_ShowStr(0,32,(uint8_t *)buf,2);

	p = buf;
	p = Dbg_PutStr(p,"F:");
	p = Dbg_PutInt(p,Mode_GetFlag());
	p = Dbg_PutStr(p," M:");
	p = Dbg_PutInt(p,Mode_Get());
	p = Dbg_PutStr(p," Y:");
	p = Dbg_PutInt(p,(int32_t)IMU_GetYaw());
	*p = '\0';
	OLED_ShowStr(0,48,(uint8_t *)buf,2);

	OLED_RefreshRAM();
}
#endif
#endif

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_I2C1_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();
  MX_TIM4_Init();
  MX_USART1_UART_Init();
  MX_USART2_UART_Init();
  /* USER CODE BEGIN 2 */
  Control_Init();
  Serial_Init();
  IMU_Init();
  Task_Init();
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    //10ms调度标志由SysTick置位,闭环任务在此执行
   if(g_control_flag)
	{
		g_control_flag = 0;
#if MAIN_DEBUG_OLED
#if ENCODER_TEST
		//编码器测试:电机刹车,只读编码器并显示
		Main_EncoderTest();
#elif MOTOR_TEST
		//电机+编码器测试:开环PWM驱动并读编码器
		Main_MotorTest();
#else
		//调试模式:不跑菜单,直接跑闭环,OLED实时显示速度环
		Main_VofaShow();
		Task_Task();
		Control_Task();
		Main_DebugShow();
#endif
#else
		IMU_Accel acc;
		Main_UartShow();
		IMU_GetAccel(&acc);
		Menu_SetAccel(acc.z);
		Menu_SetYaw(IMU_GetYaw());
		Menu_Task();
		Main_VofaShow();

		//菜单实测阶段:只在主菜单页跑闭环,进子页后电机不动
		if(Menu_GetPage() == MENU_PAGE_MAIN)
		{
			Task_Task();
			Control_Task();
		}
#endif
	}
}
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI_DIV2;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL16;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */

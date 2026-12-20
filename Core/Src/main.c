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
#include "sys.h"	//任务调度入口:状态机+任务表
#include "oled.h"	//OLED显示(直线编码计数测试)
#include "encoder.h"	//编码器计数
#include "motor.h"	//电机PWM
#include "pid.h"	//速度环PID
#include "key.h"	//按键启停
#include "tim.h"	//htim4
#include "control.h"	//Control_GetYaw/Control_SetYawZero
#include "imu.h"	//uart2_init/performCaliBias:IMU航向串口与零偏校准
#include "usart.h"	//huart2:给IMU发配置指令


/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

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
//原串口/VOFA等函数迁移到 Core/Ctrl/sys.c 的任务里,由 SysRun() 调度
//---- 直线编码计数临时测试:只保留直线行驶+编码计数,不跑剧本/角度环/循迹 ----
#define STRAIGHT_TG	30		//直线测试目标速度,脉冲/10ms(与标准版基准速度一致)
#define STRAIGHT_TIMEOUT_MS	15000	//单次自动超时停车,防跑飞
#define ANG_KP			-0.2f	//角度环Kp(与标准版g_param一致:右转为正,取负)
#define ANG_LIMIT		10		//角度环差速限幅±10脉冲/10ms(同标准版ANGLE_LIMIT)

//无符号整数转十进制
static uint8_t *SE_PutUint(uint8_t *p,uint32_t v)
{
	uint8_t tmp[10];
	uint8_t n = 0;
	do { tmp[n++] = (uint8_t)('0' + v%10); v /= 10; } while(v && n < 10);
	while(n > 0) *p++ = tmp[--n];
	return p;
}

//有符号整数转十进制
static uint8_t *SE_PutInt(uint8_t *p,int32_t v)
{
	if(v < 0){ *p++ = '-'; v = -v; }
	return SE_PutUint(p,(uint32_t)v);
}

//给IMU配置100Hz输出(同sys.c):解锁->RRATE=0x0009->保存
static void SE_ImuSetRate100Hz(void)
{
	uint8_t key[5]  = {0x55,0xAA,0x13,0x8E,0x5F};	//解锁
	uint8_t rate[5] = {0x55,0xAA,0x02,0x09,0x00};	//RRATE=100Hz
	uint8_t save[5] = {0x55,0xAA,0x00,0x00,0x00};	//保存

	HAL_Delay(300);	//等模块上电稳定
	HAL_UART_Transmit(&huart2,key,5,100);
	HAL_Delay(100);
	HAL_UART_Transmit(&huart2,rate,5,100);
	HAL_Delay(100);
	HAL_UART_Transmit(&huart2,save,5,100);
	HAL_Delay(100);
}

//给IMU发重启指令:解锁->SAVE写0x00FF,校准/配置生效后恢复数据流
static void SE_ImuReboot(void)
{
	uint8_t key[5]    = {0x55,0xAA,0x13,0x8E,0x5F};
	uint8_t reboot[5] = {0x55,0xAA,0x00,0xFF,0x00};

	HAL_UART_Transmit(&huart2,key,5,100);
	HAL_Delay(100);
	HAL_UART_Transmit(&huart2,reboot,5,100);
	HAL_Delay(1500);	//等模块重启并恢复输出
}

//上电IMU零偏校准(同sys.c):提示保持静止,模块内部解锁->BIAS_CAL->静止6s->保存->重启
static void SE_ImuBiasCal(void)
{
	OLED_ClearRAM();
	OLED_ShowStr(0,16,(uint8_t *)"IMU BIAS CAL",2);
	OLED_ShowStr(0,32,(uint8_t *)"KEEP STILL 7s",2);
	OLED_RefreshRAM();
	performCaliBias();
	SE_ImuReboot();	//校准保存后重启模块,否则Yaw可能卡死不再更新
	OLED_ClearRAM();
	OLED_ShowStr(0,24,(uint8_t *)"CAL DONE",2);
	OLED_RefreshRAM();
	HAL_Delay(600);
}

//画四行8x16:标题/L R累计脉冲/耗时ms/状态
static void SE_Show(const char *state,int32_t totl,int32_t totr,uint32_t ms)
{
	uint8_t buf[24];
	uint8_t *p;

	OLED_ClearRAM();
	OLED_ShowStr(0,0,(uint8_t *)"STRAIGHT ENC",2);

	p = buf;
	*p++='L'; *p++=':';
	p = SE_PutInt(p,totl);
	*p++=' '; *p++='R'; *p++=':';
	p = SE_PutInt(p,totr);
	*p = '\0';
	OLED_ShowStr(0,16,buf,2);

	p = buf;
	*p++='T'; *p++=':';
	p = SE_PutUint(p,ms);
	*p++='m'; *p++='s'; *p = '\0';
	OLED_ShowStr(0,32,buf,2);

	OLED_ShowStr(0,48,(uint8_t *)state,2);
	OLED_RefreshRAM();
}
/* USER CODE END 0 */


/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */
  PID pid_l,pid_r;		//本地速度环PID(与正式速度环同参数)
  uint32_t last_ms,now;
  uint32_t t_start,t_end,elapsed;
  int32_t tot_l,tot_r;
  int16_t cl,cr;
  float pwml,pwmr;
  float bias,offf;		//航向误差/未取整差速
  int16_t offset,tgt_l,tgt_r;	//角度差速/叠加后左右目标
  uint8_t running = 0;
  uint8_t key;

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
  //SysInit();	//原完整功能入口暂时注释,直线编码测试完恢复
  OLED_Init();	//OLED初始化(I2C1)
  Key_Init();	//按键初始化(含上电稳定延时)
  uart2_init(115200);	//使能USART2接收
  SE_ImuSetRate100Hz();	//配100Hz输出(同标准版SysInit)
  SE_ImuBiasCal();	//上电静止零偏校准7s+重启(同标准版SysInit)
  HAL_TIM_PWM_Start(&htim4,TIM_CHANNEL_3);
  HAL_TIM_PWM_Start(&htim4,TIM_CHANNEL_4);
  Encoder_Init();	//启动TIM2/TIM3编码器计数
  Motor_SetPWM(0,0);	//先刹车
  SE_Show("PRESS KEY START",0,0,0);
  last_ms = HAL_GetTick();
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    //SysRun();		//原调度入口暂时注释,直线编码测试完恢复
    now = HAL_GetTick();
    if((now - last_ms) >= 10)
    {
      last_ms += 10;
      if((now - last_ms) > 50) last_ms = now;	//长时间阻塞后重新对齐节拍
      key = Key_Scan();	//每10ms扫一次按键
      if(key != 0)
      {
        if(running == 0)
        {
          //按下开始:先刷RUNNING(约100ms)再起步,计时从真正起步开始
          SE_Show("RUNNING TG30",0,0,0);
          PID_Init(&pid_l,5.0f,2.0f,0.0f,-999.0f,999.0f);
          PID_Init(&pid_r,5.0f,2.0f,0.0f,-999.0f,999.0f);
          Control_SetYawZero();	//起步瞬间取当前朝向为0度
          (void)Encoder_ReadClear(left);
          (void)Encoder_ReadClear(right);
          tot_l = 0; tot_r = 0;
          t_start = HAL_GetTick();
          last_ms = t_start;
          running = 1;
          continue;
        }
        else
        {
          //再次按下:立即刹车,抄下累计与耗时后显示结果
          Motor_SetPWM(0,0);
          t_end = HAL_GetTick();
          tot_l += Encoder_ReadClear(left);
          tot_r += Encoder_ReadClear(right);
          elapsed = t_end - t_start;
          running = 0;
          SE_Show("STOP KEY:RESTART",tot_l,tot_r,elapsed);
          last_ms = HAL_GetTick();
          continue;
        }
      }
      if(running)
      {
        //角度环(航向保持0度):同标准版PD,右转Yaw为正;左目标=基准-offset,右目标=基准+offset
        bias = 0.0f - Control_GetYaw();
        if(bias < -180.0f) bias += 360.0f;
        if(bias > 180.0f) bias -= 360.0f;
        offf = ANG_KP * bias;
        if(offf > (float)ANG_LIMIT) offf = (float)ANG_LIMIT;
        if(offf < -(float)ANG_LIMIT) offf = -(float)ANG_LIMIT;
        offset = (int16_t)offf;
        tgt_l = (int16_t)(STRAIGHT_TG - offset);
        tgt_r = (int16_t)(STRAIGHT_TG + offset);
        //直线速度环:两轮按角度目标+基准30,不加循迹差速
        cl = Encoder_ReadClear(left);
        cr = Encoder_ReadClear(right);
        tot_l += cl;
        tot_r += cr;
        pwml = PID_Calc(&pid_l,(float)tgt_l,(float)cl,0.01f);
        pwmr = PID_Calc(&pid_r,(float)tgt_r,(float)cr,0.01f);
        Motor_SetPWM((int16_t)pwml,(int16_t)pwmr);
        if((HAL_GetTick() - t_start) >= STRAIGHT_TIMEOUT_MS)
        {
          Motor_SetPWM(0,0);	//超时自动停
          t_end = HAL_GetTick();
          tot_l += Encoder_ReadClear(left);
          tot_r += Encoder_ReadClear(right);
          elapsed = t_end - t_start;
          running = 0;
          SE_Show("TIMEOUT STOP",tot_l,tot_r,elapsed);
          last_ms = HAL_GetTick();
        }
      }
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

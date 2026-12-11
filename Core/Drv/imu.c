//硬件层:六轴IMU,USART2,PA2(TX)/PA3(RX),115200bps
//串口接收与数据解析放在一起,结构参照厂家例程
#include "imu.h"
#include "usart.h"

#define IMU_FRAME_LEN	11

static IMU_Angle s_angle;		//角度,单位度
static IMU_Gyro s_gyro;			//角速度,单位度每秒
static IMU_Accel s_accel;		//加速度,单位米每二次方秒
static IMU_Quat s_quat;			//四元数
static float s_zero;			//yaw零位基准,单位度
static uint8_t s_updated;		//收到过角度帧
static uint32_t s_boot_ms;		//上电时刻,用于避开模块启动期

static uint8_t s_rx[IMU_FRAME_LEN];	//当前帧缓冲
static uint8_t s_index;				//帧缓冲写指针

//配置命令:解锁(手册要求所有设置先解锁)
static const uint8_t s_unlock[5] = {0x55,0xAA,0x13,0x8E,0x5F};
//配置命令:输出速率100Hz,RRATE寄存器0x02,值0x09
static const uint8_t s_rate100[5] = {0x55,0xAA,0x02,0x09,0x00};
//配置命令:保存
static const uint8_t s_save[5] = {0x55,0xAA,0x00,0x00,0x00};

//串口2发5字节命令,结构仿厂家例程SART2_SendBytes
static void IMU_SendCmd(uint8_t *cmd)
{
	uint8_t i;

	for(i=0;i<5;i++) HAL_UART_Transmit(&huart2,&cmd[i],1,0xFFFF);
}

//和校验:前10字节相加,uint8_t自动只留低8位
static uint8_t IMU_CheckSum(void)
{
	uint8_t sum,i;

	sum = 0;
	for(i=0;i<10;i++) sum += s_rx[i];
	return sum;
}

//拼低字节在前的int16
static int16_t IMU_GetInt16(uint8_t low,uint8_t high)
{
	return (int16_t)((high<<8)|low);
}

//解析一帧完整数据,按功能字分别填充
static void IMU_ParseFrame(void)
{
	int16_t v[4];
	uint8_t i;

	if(IMU_CheckSum()!=s_rx[10]) return;	//校验失败整帧丢弃

	for(i=0;i<4;i++) v[i] = IMU_GetInt16(s_rx[2+i*2],s_rx[3+i*2]);

	switch(s_rx[1])
	{
		case 0xBB:				//角度
			s_angle.roll  = (float)v[0]/32768.0f*180.0f;
			s_angle.pitch = (float)v[1]/32768.0f*180.0f;
			s_angle.yaw   = (float)v[2]/32768.0f*180.0f;
			//手册启动时间500ms,避开未稳定期后再记零位
			if(!s_updated && (HAL_GetTick()-s_boot_ms)>=500) s_zero = s_angle.yaw;
			s_updated = 1;
			break;
		case 0xAA:				//角速度
			s_gyro.x = (float)v[0]/32768.0f*2000.0f;
			s_gyro.y = (float)v[1]/32768.0f*2000.0f;
			s_gyro.z = (float)v[2]/32768.0f*2000.0f;
			break;
		case 0xCC:				//加速度
			s_accel.x = (float)v[0]/32768.0f*16.0f*9.8f;
			s_accel.y = (float)v[1]/32768.0f*16.0f*9.8f;
			s_accel.z = (float)v[2]/32768.0f*16.0f*9.8f;
			break;
		case 0xDD:				//四元数
			s_quat.q0 = (float)v[0]/32768.0f;
			s_quat.q1 = (float)v[1]/32768.0f;
			s_quat.q2 = (float)v[2]/32768.0f;
			s_quat.q3 = (float)v[3]/32768.0f;
			break;
		default:
			break;
	}
}

//逐字节拼帧
static void IMU_ParseByte(uint8_t d)
{
	s_rx[s_index++] = d;
	if(s_index==1 && d!=0x5A)	//第一个字节不是帧头,丢弃重来
	{
		s_index = 0;
		return;
	}
	if(s_index==2 && d!=0xAA && d!=0xBB && d!=0xCC && d!=0xDD && d!=0xEE)
	{	//第二字节不是已知帧型,立即重同步,不等空转9字节
		s_index = 0;
		if(d==0x5A) s_rx[s_index++] = d;	//恰好是新帧头,留着
		return;
	}
	if(s_index>=IMU_FRAME_LEN)	//收满11字节解析
	{
		IMU_ParseFrame();
		s_index = 0;
	}
}

//USART2接收中断:读一个字节喂给解析,自己清标志
void USART2_IRQHandler(void)
{
	if(__HAL_UART_GET_FLAG(&huart2,UART_FLAG_RXNE)!=RESET)
	{
		IMU_ParseByte((uint8_t)(huart2.Instance->DR & 0xFFU));
	}
	if(__HAL_UART_GET_FLAG(&huart2,UART_FLAG_ORE)!=RESET)
	{
		__HAL_UART_CLEAR_OREFLAG(&huart2);
	}
}

//初始化:开接收中断,模块上电自动输出无需请求指令
void IMU_Init(void)
{
	s_boot_ms = HAL_GetTick();		//记录上电时刻
	HAL_NVIC_SetPriority(USART2_IRQn,2,2);
	HAL_NVIC_EnableIRQ(USART2_IRQn);

	//把角度帧速率提到100Hz:解锁→设置→保存,结构仿厂家例程
	IMU_SendCmd((uint8_t *)s_unlock);
	HAL_Delay(100);
	IMU_SendCmd((uint8_t *)s_rate100);
	HAL_Delay(100);
	IMU_SendCmd((uint8_t *)s_save);

	__HAL_UART_ENABLE_IT(&huart2,UART_IT_RXNE);
}

//读取角度
void IMU_GetAngle(IMU_Angle *a)
{
	*a = s_angle;
}

//读取角速度
void IMU_GetGyro(IMU_Gyro *g)
{
	*g = s_gyro;
}

//读取加速度
void IMU_GetAccel(IMU_Accel *a)
{
	*a = s_accel;
}

//读取四元数
void IMU_GetQuat(IMU_Quat *q)
{
	*q = s_quat;
}

//相对航向角,单位度,双向跨0修正
float IMU_GetYaw(void)
{
	float yaw;

	if(!s_updated) return 0.0f;
	yaw = s_angle.yaw - s_zero;
	if(yaw>180.0f) yaw -= 360.0f;
	else if(yaw<-180.0f) yaw += 360.0f;
	return yaw;
}

//当前朝向记为0基准
void IMU_SetZero(void)
{
	if(s_updated) s_zero = s_angle.yaw;
}

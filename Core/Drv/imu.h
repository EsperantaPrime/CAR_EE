//硬件层:六轴IMU,USART2,PA2(TX)/PA3(RX),115200bps
#ifndef __IMU_H
#define __IMU_H

#include "main.h"

//角度,单位度
typedef struct
{
	float roll;			//横滚角
	float pitch;		//俯仰角
	float yaw;			//航向角,-180~180
} IMU_Angle;

//角速度,单位度每秒
typedef struct
{
	float x;
	float y;
	float z;
} IMU_Gyro;

//加速度,单位米每二次方秒
typedef struct
{
	float x;
	float y;
	float z;
} IMU_Accel;

//四元数
typedef struct
{
	float q0;
	float q1;
	float q2;
	float q3;
} IMU_Quat;

void IMU_Init(void);
void IMU_GetAngle(IMU_Angle *a);
void IMU_GetGyro(IMU_Gyro *g);
void IMU_GetAccel(IMU_Accel *a);
void IMU_GetQuat(IMU_Quat *q);
float IMU_GetYaw(void);			//相对航向角,单位度
void IMU_SetZero(void);			//当前朝向记为0基准

#endif

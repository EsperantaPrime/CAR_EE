//硬件层:六轴IMU(厂家Gyro.h的HAL适配版)
#ifndef __GYRO_H
#define __GYRO_H

#include "main.h"

#define EN_USART2_RX 			1		//使能（1）/禁止（0）串口2接收


#ifndef u8
#define u8 uint8_t
#endif

#ifndef u16
#define u16 uint16_t
#endif

#ifndef u32
#define u32 uint32_t
#endif

#ifndef u64
#define u64 uint64_t
#endif

void uart2_init(u32 bound);


/*============================================================================
 * 数据结构定义 - 六轴传感器数据
 *===========================================================================*/

/**
 * @brief 角度结构体 (单位: 度)
 */
struct SAngle
{
    float Roll;   // 横滚角  (-180° ~ +180°)
    float Pitch;  // 俯仰角  (-180° ~ +180°)
    float Yaw;    // 航向角  (-180° ~ +180°)
};

/**
 * @brief 角速度结构体 (单位: °/s)
 */
struct SGyro
{
    float wx;     // X轴角速度  (±2000°/s)
    float wy;     // Y轴角速度  (±2000°/s)
    float wz;     // Z轴角速度  (±2000°/s)
    
    // 原始数据(用于调试)
    short rawWx;
    short rawWy;
    short rawWz;
};

/**
 * @brief 加速度结构体 (单位: m/s2)
 */
struct SAccel
{
    float ax;     // X轴加速度  (±16g)
    float ay;     // Y轴加速度  (±16g)
    float az;     // Z轴加速度  (±16g)
    
    // 原始数据(用于调试)
    short rawAx;
    short rawAy;
    short rawAz;
};

/**
 * @brief 四元数结构体 (归一化单位)
 */
struct SQuat
{
    float q0;     // 四元数 q0
    float q1;     // 四元数 q1
    float q2;     // 四元数 q2
    float q3;     // 四元数 q3
};

/*============================================================================
 * 全局变量声明
 *===========================================================================*/

extern struct SAngle  stcAngle;   // 角度数据
extern struct SGyro   stcGyro;    // 角速度数据
extern struct SAccel  stcAccel;   // 加速度数据
extern struct SQuat   stcQuat;    // 四元数数据
extern volatile uint16_t g_imu_angle_frames;  //角度帧计数(调试帧率)
extern volatile uint16_t g_imu_raw_bytes;     //串口2原始字节计数(调试)
extern volatile uint16_t g_imu_cnt_gyro;   //AA帧计数(调试)
extern volatile uint16_t g_imu_cnt_accel;  //CC帧计数(调试)
extern volatile uint16_t g_imu_cnt_quat;   //DD帧计数(调试)
extern volatile uint16_t g_imu_cnt_bad;    //坏帧计数(调试)

float GyroX(void);
float GyroY(void);
float GyroZ(void);

float Yaw(void);
float Roll(void);
float Pitch(void);

#endif

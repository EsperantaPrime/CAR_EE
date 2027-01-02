//配置层:集中管理各模块宏定义,按Drv/Algo/Ctrl层级与源文件归类
#ifndef __CONFIG_H
#define __CONFIG_H

/* ==================== Drv 驱动层 ==================== */

/* ---------------- Drv/motor.c ---------------- */
#define MOTOR_PULSE_WIDTH_MAXIMUM		999				//PWM量程上限
#define MOTOR_PULSE_PERIOD				799				//TIM4 ARR,64MHz/4/800=20kHz
#define MOTOR_DEAD_ZONE					120				//启动死区,约15%占空比

/* ---------------- Drv/imu.c ---------------- */
#define YAW_GAIN_POS					1.01500f		//正向标度补偿
#define YAW_GAIN_NEG					1.00890f		//负向标度补偿
#define YAW_NOISE_DEG					0.1f			//小于该增量视为噪声,不补偿

/* ---------------- Drv/sensor.h ---------------- */
#define SENSOR_CHANNEL_COUNT			11				//通道数
#define SENSOR_ACTIVE_LEVEL				1				//压线有效电平

/* ---------------- Drv/key.h ---------------- */
#define KEY_PB11						0x01			//下移/选择
#define KEY_PC13						0x02			//确认/返回
#define KEY_DEBOUNCE_COUNT				2				//消抖采样次数

/* ---------------- Drv/oled.h ---------------- */
#define OLED_ADDRESS					0x78
#define SCREEN_PAGE_NUM					8
#define SCREEN_COLUMN					128
#define SCREEN_ROW						64

/* ---------------- Drv/serial.h ---------------- */
#define SERIAL_LINE_LENGTH				4				//最多缓存行数
#define SERIAL_ROW_LENGTH				100				//每行最大字节数
#define SERIAL_RECEIVE_OK				0				//正常接收
#define SERIAL_RECEIVE_DROP				1				//丢弃本行
#define SERIAL_TX_LENGTH				128				//DMA发送帧最大字节数
#define SERIAL_TX_TIMEOUT				100000			//等待上一帧发完的上限

/* ---------------- Drv/eeprom.h ---------------- */
#define I2C_HANDLE						hi2c1
#define AT24C02_ADDRESS					0xA0
#define AT24C02_PAGE_SIZE				8
#define AT24C02_BYTES					(uint16_t)256
#define AT24C02_TIMEOUT					200
#define AT24C02_ADDRESS_SIZE			I2C_MEMADD_SIZE_8BIT

/* ---------------- Drv/vofa.h ---------------- */
#define VOFA_DATA_FORMAT				"FireWater"			//数据引擎,FireWater
#define VOFA_printf						vofa_printf			//打印出口,轻量%.2f防超32KB链接上限
#define PID_LEFT_MOTOR					0					//波形组:左轮速度环
#define PID_RIGHT_MOTOR					1					//波形组:右轮速度环
#define PID_TURN						2					//波形组:循迹转向
#define PID_ANGLE						3					//波形组:角度环
#define PID_ENCODER						4					//波形组:编码器统计
#define VOFA_DATAPACK_HEAD				'='					//VOFA命令帧头
#define VOFA_DATAPACK_END				'\n'				//VOFA命令帧尾
#define VOFA_DATAPACK_MAXLEN			200					//VOFA命令最大长度
#define VOFA_DRAW_FLAG					PID_ANGLE		//当前打印的波形组

/* ==================== Algo 算法层 ==================== */
//Algo/pid.c、pid.h 无宏定义

/* ==================== Ctrl 控制层 ==================== */

/* ---------------- Ctrl/control.h ---------------- */
#define CONTROL_PERIOD					0.01f			//控制周期,单位s
#define PARAM_FLAG						0xB2			//EEPROM参数有效标志

/* ---------------- Ctrl/control.c ---------------- */
#define ANGLE_OUTPUT_LIMIT				12				//角度环输出限幅,脉冲/10ms
#define PIVOT_SPEED						35				//原地转单轮目标速度,脉冲/10ms
#define ANGLE_PROPORTIONAL_GAIN			(-1.25f)		//角度环比例
#define ANGLE_DERIVATIVE_GAIN			(-25.0f)		//角度环微分

#define VELOCITY_PROPORTIONAL_GAIN		(5.0f)			//速度环比例
#define VELOCITY_INTEGRAL_GAIN			(20.0f)			//速度环积分
#define VELOCITY_DERIVATIVE_GAIN		(0.0f)			//速度环微分

#define TASK_DISTANCE_KP				0.046f			//距离环比例
#define TASK_DISTANCE_KD				0.0f			//距离环微分

#define IMU_YAW_DIRECTION				1.0f			//右转为正,方向不符取-1.0f
#define YAW_JUMP_MINIMUM				20.0f			//Yaw跳变判定最小阈值,单位度
#define YAW_JUMP_RATE					0.4f			//每ms允许转角,度/ms

/* ---------------- Ctrl/line.h ---------------- */
#define LINE_PROPORTIONAL_GAIN       	18.0f			//循迹环比例
#define LINE_INTEGRAL_GAIN        		80.0f			//循迹环积分
#define LINE_DERIVATIVE_GAIN      	  	0.04f			//循迹环微分
#define LINE_PERIOD    					0.01f			//控制周期,单位s
#define LINE_CORRECTION_MAXIMUM  		80				//输出限幅±80脉冲

/* ---------------- Ctrl/menu.h ---------------- */
#define MENU_PAGE_MAIN					0				//主菜单
#define MENU_PAGE_IMU					1				//IMU数据
#define MENU_PAGE_UART					2				//串口消息
#define MENU_PAGE_GRAY					3				//灰度数据
#define MENU_PAGE_SET					4				//系统设置
#define MENU_PAGE_TIME					5				//时间设置
#define MENU_PAGE_LANG					6				//语言选择
#define MENU_PAGE_DEBUG					7				//调试模式

/* ---------------- Ctrl/menu.c ---------------- */
#define MENU_ROW_HEIGHT					16				//选项行高
#define MENU_MAIN_COUNT					5				//主菜单选项数,不含标题
#define MENU_SET_COUNT					3				//系统设置项数
#define MENU_LANGUAGE_COUNT				3				//语言选项数
#define MENU_LIVE_REFRESH_INTERVAL		200				//实时页面刷新间隔,ms
#define MENU_TITLE_HEIGHT				16				//标题行高
#define MENU_VISIBLE_ROWS				3				//标题下显示3项

/* ---------------- Ctrl/task.c ---------------- */
#define TASK_SPEED						97				//正常速度,脉冲/10ms
#define TASK_ANGLE_TOLERANCE			2.0f			//直段原地转到位容差,度
#define TASK_STRAIGHT_PULSES			6300			//直段定长兜底,左右平均脉冲累计(A→C实测)
#define TASK_PRESS_MINIMUM_ODOMETER		2000			//压线提前的最小里程,防转完还压着弧尾线
#define TASK_STRAIGHT_END_SPEED			25				//直段末端速度,脉冲/10ms
#define TASK_ARC_CONFIRM_LINE_STEPS		30				//弧段至少确认压线拍数,够数才允许判出弧
#define TASK_ARC_TURN_ANGLE				180.0f			//弧段出弧所需相对入弧转角,度
#define TASK_ARC_TURN_TOLERANCE			3.0f			//弧段转角到位容差,度

#define TASK_ANGLE_POINT_A				41.945595f		//直段目标角 atan(80/83),R=40,补偿2度
#define TASK_ANGLE_POINT_C				138.054405f		//180-A
#define TASK_ANGLE_POINT_B				(-53.465595f)	//弧段调整角,入口按1.5度补偿
#define TASK_ANGLE_POINT_D				230.455595f		//180+A,入口按1.5度补偿
#define TASK_ANGLE_POINT_E				37.659808f		//首圈A→C特殊角 atan(80/100)

#define TASK_LAP_COUNT					4				//跑满圈数, 4圈(16段)后停车

#endif

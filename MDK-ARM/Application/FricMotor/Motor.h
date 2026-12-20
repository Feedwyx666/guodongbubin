#ifndef __MOTOR_H
#define __MOTOR_H


#include "main.h"
#include "CAN_receive.h"
#include "pid.h"
#include "remote_control.h"
#include <stdbool.h>



#define InitialShootRPM 9500

#define SHOOT_MOTOR_MAX_OUT 16384.0f
#define SHOOT_MOTOR_PID_KP 7.5f
#define SHOOT_MOTOR_PID_KI 0.15f
#define SHOOT_MOTOR_PID_KD 1.5f
#define SHOOT_MOTOR_MAX_IOUT 5000.0f

#define CH5_NOTHOLD 0
#define CH5_HOLDING 1
#define CH5_SIGNALTOSHOOT 2

typedef enum
{
	CHASSIS_NO_MOVE = 0,		// 断电，右拨杆向下
	CHASSIS_HEADLESS,			// 无头模式，左拨杆向上
	CHASSIS_NORMAL,				// 普通模式，左拨杆居中
	CHASSIS_RECENTER,			// 回正模式，左拨杆向下
} chassis_mode_e;

typedef enum
{
	SPIN_OFF = 0,				// 不旋转，右拨杆居中
	SPIN_ON,					// 小陀螺，右拨杆向上
} chassis_spin_e;

// 底盘平移速度（车体坐标系）
typedef struct
{
	fp32 vx;					// 前进方向
	fp32 vy;					// 横移方向
	fp32 wz;					// 自转方向
} chassis_twist_t;

// 单个底盘电机
typedef struct
{
	const motor_measure_t	*motor_point;
	pid_type_def			speed_pid;
	int16_t					speed_rpm;			// 反馈转速
	int16_t					speed_rpm_set;		// 目标转速
	int16_t					give_current;		// PID 输出电流
} chassis_motor_t;

typedef struct
{
	const RC_ctrl_t			*chassis_remote_point;

	chassis_mode_e			chassis_mode;
	chassis_spin_e			chassis_spin;

	chassis_twist_t			chassis_speed_set;
	chassis_motor_t			chassis_motor[4];

	int16_t					rc_ch[5];
	int16_t					spin;
} chassis_para_t;

chassis_mode_e get_chassis_mode(void);

#endif

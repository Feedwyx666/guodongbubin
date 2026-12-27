#ifndef __MOTOR_H
#define __MOTOR_H


#include "main.h"
#include "CAN_receive.h"
#include "pid.h"
#include "remote_control.h"
#include <stdbool.h>



#ifndef PI
#define PI 3.14159265f
#endif

/* 底盘麦轮运动学、斜坡与功率/转速限幅参数 */
#define CHASSIS_WZ_R                0.5f      // 麦轮自转臂长权重系数
#define CHASSIS_SPEED_K             15.0f     // 摇杆速度映射到 3508 目标转速 (rpm) 的比例系数
#define CHASSIS_SPIN_WZ             500       // 无头小陀螺自转速度指令
#define CHASSIS_WHEEL_MAX_RPM       8500.0f   // 3508 单轮最高允许目标转速（超限时四轮等比例缩放防小陀螺跑偏）
#define CHASSIS_TRANS_RAMP_STEP     4.0f      // 平移指令斜坡步进 (摇杆单位 / 1ms，约 0.16s 柔和满速防打滑掉压)
#define CHASSIS_WZ_RAMP_STEP        3.0f      // 旋转指令斜坡步进 (wz 单位 / 1ms)
#define CHASSIS_TOTAL_CUR_LIMIT     40000.0f  // 四轮总电流预算上限（超限时四轮等比例缩放功率防底盘掉压超功率）

#define InitialShootRPM 9500

#define SHOOT_MOTOR_MAX_OUT 16384.0f
#define SHOOT_MOTOR_PID_KP 7.5f
#define SHOOT_MOTOR_PID_KI 0.15f
#define SHOOT_MOTOR_PID_KD 1.5f
#define SHOOT_MOTOR_MAX_IOUT 5000.0f

/* 底盘跟随模式（左拨杆在下 CHASSIS_RECENTER）角度差 PID 参数 */
#define CHASSIS_FOLLOW_PID_KP       450.0f    // wz / rad（约 75 wz ≈ 1 rad/s）
#define CHASSIS_FOLLOW_PID_KI       0.15f     // 微弱抗饱和积分，消除坡面车头跟随残余静差
#define CHASSIS_FOLLOW_PID_KD       12.0f
#define CHASSIS_FOLLOW_D_LPF_ALPHA  0.25f     // 跟随微分先行低通系数
#define CHASSIS_FOLLOW_MAX_OUT      600.0f    // 最大跟随角速度指令（小陀螺为 500）
#define CHASSIS_FOLLOW_MAX_IOUT     45.0f     // 修复原 0.0f 导致积分永久失效的问题
#define CHASSIS_FOLLOW_DEADZONE     0.02f     // 对齐无缝死区 (rad，约 ±1.1°)
#define CHASSIS_FOLLOW_DIR          (1.0f)    // 跟随方向（若反向跑飞改为 -1.0f）

#define CH5_NOTHOLD 0
#define CH5_HOLDING 1
#define CH5_SIGNALTOSHOOT 2

typedef enum
{
	CHASSIS_NO_MOVE = 0,		// 断电，右拨杆向下
	CHASSIS_HEADLESS,			// 无头模式，左拨杆向上
	CHASSIS_NORMAL,				// 普通模式，左拨杆居中
	CHASSIS_RECENTER,			// 底盘跟随模式，左拨杆向下（车头对齐云台）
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
	fp32					speed_rpm_set;		// 等比例限幅后的目标转速 (rpm)
	int16_t					give_current;		// PID 输出电流
} chassis_motor_t;

typedef struct
{
	const RC_ctrl_t			*chassis_remote_point;

	chassis_mode_e			chassis_mode;
	chassis_spin_e			chassis_spin;

	chassis_twist_t			chassis_speed_cmd;	// 斜坡前期望速度
	chassis_twist_t			chassis_speed_set;	// 斜坡平滑后车体速度
	chassis_motor_t			chassis_motor[4];
	pid_type_def			follow_pid;			// 底盘跟随云台角度差 PID

	int16_t					rc_ch[5];
	int16_t					spin;
} chassis_para_t;

chassis_mode_e get_chassis_mode(void);

#endif

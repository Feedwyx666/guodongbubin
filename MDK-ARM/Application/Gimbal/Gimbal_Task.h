#ifndef __GIMBAL_TASK_H
#define __GIMBAL_TASK_H


#include "main.h"
#include "CAN_receive.h"
#include "pid.h"
#include "remote_control.h"
#include <stdbool.h>


/*------------------------------------------------------------------------------
 * PID 参数
 
 速度环 Kp 太大 → 高频震动发声（肉眼几乎看不出摆动，但嗡嗡巨响、手摸发麻）；
位置环 Kp 太大 → 低频左右摇摆（肉眼明显看到云台停下时过冲、左右晃几下）。

 *----------------------------------------------------------------------------*/
// yaw 速度环
#define GIMBAL_YAW_SPEED_KP				320.0f // 配合 35Hz 陷波 + 18Hz 二阶低通，高刚度低滞后且高频静音
#define GIMBAL_YAW_SPEED_KI				0.4f   // 在 KP=320 下转折频率仅 0.2Hz，补满静刚度、压 0 稳态偏置且不超调
#define GIMBAL_YAW_SPEED_KD				0.0f			//kd2.5
#define GIMBAL_YAW_SPEED_MAX_OUT		16000.0f  //16384
#define GIMBAL_YAW_SPEED_MAX_IOUT		2500.0f

// pitch 速度环
#define GIMBAL_PITCH_SPEED_KP			100.0f
#define GIMBAL_PITCH_SPEED_KI			0.0f
#define GIMBAL_PITCH_SPEED_KD			2.0f
#define GIMBAL_PITCH_SPEED_MAX_OUT		18000.0f
#define GIMBAL_PITCH_SPEED_MAX_IOUT		5000.0f

// yaw 位置环：
#define GIMBAL_YAW_POSITION_KP			240.0f // 配合高刚度内环 (SPEED_KP=320)，进一步压小陀螺波动至 ~±1.2°
#define GIMBAL_YAW_POSITION_KI			0.0f   // 纯双 P 防积分饱和；若需静止抗推可微加 0.05~0.15
#define GIMBAL_YAW_POSITION_KD			0.5f
#define GIMBAL_YAW_POSITION_MAX_OUT		300.0f
#define GIMBAL_YAW_POSITION_MAX_IOUT	25.0f

// pitch 位置环
#define GIMBAL_PITCH_POSITION_KP		0.15f
#define GIMBAL_PITCH_POSITION_KI		0.0f
#define GIMBAL_PITCH_POSITION_KD		0.05f
#define GIMBAL_PITCH_POSITION_MAX_OUT	30.0f
#define GIMBAL_PITCH_POSITION_MAX_IOUT	5000.0f

#define GIMBAL_YAW_MOTOR			0

#define PI 3.14159265f



typedef struct
{
	const motor_measure_t	*gimbal_motor_point;
	pid_type_def			speed_pid;
	int16_t					speed_rpm;			// 反馈转速
	fp32					speed_set;			// 位置环输出，作为速度环目标
	int16_t					give_current;		// PID 输出电流
} gimbal_motor_t;

// 云台全部参数与状态
typedef struct
{
	const RC_ctrl_t			*gimbal_remote_point;
	const fp32				*gimbal_ins_angle_point;	// IMU 欧拉角，[0] = yaw
	const fp32				*gimbal_ins_gyro_point;	// IMU 欧拉角，[0] = yaw

	gimbal_motor_t			gimbal_motor[2];			// [0] yaw，[1] pitch
	pid_type_def			gimbal_yaw_position_pid;
	pid_type_def			gimbal_pitch_position_pid;

	// yaw 多圈累计
	uint16_t				now_yaw_ecd;
	uint16_t				last_yaw_ecd;
	int32_t					now_yaw_absolutely_ecd;		// 连续多圈编码器值（带符号）
	fp32					yaw_relatively_angle;		// 相对角度（弧度），0 = 正前方

	// yaw 位置环设定量（世界系，弧度）
	fp32					yaw_angle_set;
	fp32					yaw_angle_ins;				// IMU 当前 yaw，范围 [-PI, PI]

	// pitch 位置环设定量（编码器计数）
	fp32					pitch_ecd_set;
	uint16_t				pitch_ecd_now;

	uint8_t					last_mode;					// 上一次的模式；初值/下电后置为 CHASSIS_NO_MOVE，
														// 表示"下次进入无头/普通模式需要重新锁定 yaw 设定值"
	fp32 yaw_omega_filt;   // 保存摇杆低通滤波状态
	fp32 yaw_omega_cmd;
	fp32 yaw_rpm_filt;
	fp32 yaw_cur_filt;     // 输出电流一阶低通滤波状态（抑制高频嗡鸣）
	fp32 notch_x1;         // 35Hz 二阶陷波滤波器状态
	fp32 notch_x2;
	fp32 notch_y1;
	fp32 notch_y2;
	fp32 lpf_x1;           // 18Hz 二阶巴特沃斯低通滤波器状态
	fp32 lpf_x2;
	fp32 lpf_y1;
	fp32 lpf_y2;
	
} gimbal_para_t;


const fp32 *get_gimbal_yaw_relative_angle_point(void);



#endif

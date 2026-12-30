#ifndef __GIMBAL_TASK_H
#define __GIMBAL_TASK_H


#include "main.h"
#include "CAN_receive.h"
#include "pid.h"
#include "remote_control.h"
#include <stdbool.h>

/* 云台板 Gimbal_Task 仅负责 200Hz 状态转发 (0x302) 与 40Hz 视觉反馈 (0x101)；
 * Yaw 6020 PID 参数在底盘板 chassis/.../Gimbal_Task.h，Pitch 参数在云台板 dm_task.h */

#ifndef PI
#define PI 3.14159265f
#endif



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
	
} gimbal_para_t;


const fp32 *get_gimbal_yaw_relative_angle_point(void);



#endif

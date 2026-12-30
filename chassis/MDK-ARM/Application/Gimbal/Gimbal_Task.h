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
#define GIMBAL_YAW_SPEED_KP				320.0f // 配合 18Hz 反馈低通 + 35Hz 总输出陷波，高刚度且高频静音
#define GIMBAL_YAW_SPEED_KI				0.0f   // 内环纯比例，稳态静差由外环小范围抗饱和积分消除
#define GIMBAL_YAW_SPEED_KD				0.0f
#define GIMBAL_YAW_SPEED_MAX_OUT		16000.0f  // GM6020 电流模式满量程 16384
#define GIMBAL_YAW_SPEED_MAX_IOUT		2500.0f

// yaw 位置环（手动模式）：
#define GIMBAL_YAW_POSITION_KP			150.0f // 适配云台 IMU 闭环，响应迅速无超调
#define GIMBAL_YAW_POSITION_KI			0.12f  // 仅在松手且误差 <4.6° 细调区内启用，消除 ~3° 静摩擦死区静差
#define GIMBAL_YAW_POSITION_KD			0.5f   // 直接乘云台世界系角速度 (rpm / (rad/s)) 提供无阶跃冲击速率阻尼
#define GIMBAL_YAW_POSITION_MAX_OUT		300.0f
#define GIMBAL_YAW_POSITION_MAX_IOUT	15.0f  // 细调区最大积分补偿转速 (±15 rpm -> ±4800 电流，足以破除静摩擦且不超调)

// yaw 自瞄专用 PID 与速度前馈（仅 aimbot_active == 1 时生效，不影响手动手感）
#define GIMBAL_YAW_AIMBOT_POS_KP		340.0f // 自瞄位置环 Kp（大幅压低匀速追靶滞后与切板响应时间）
#define GIMBAL_YAW_AIMBOT_POS_KI		0.35f  // 自瞄细调积分 Ki（更快消除静摩擦静差）
#define GIMBAL_YAW_AIMBOT_POS_KD		0.35f  // 自瞄世界系角速度阻尼 Kd（避免匀速追靶时过度反向拖拽）
#define GIMBAL_YAW_AIMBOT_SPEED_KP		320.0f // 自瞄速度内环 Kp（默认同手动 320，可独立微调）
#define GIMBAL_YAW_AIMBOT_FRIC_GAIN		0.60f  // 自瞄小角度破静摩擦前馈系数
#define GIMBAL_YAW_AIMBOT_VEL_FF_GAIN	1.00f  // 视觉目标角速度前馈系数（1.0=满前馈，消除匀速扫靶稳态落后）
#define GIMBAL_YAW_AIMBOT_VEL_LPF_ALPHA	0.25f  // 视觉目标角速度一阶低通系数
#define GIMBAL_YAW_AIMBOT_JUMP_THRES	0.035f // 单帧角度跳变阈值 (~2°)：超过此值判为小陀螺切装甲板，不污染速度前馈

#define GIMBAL_YAW_MOTOR			0

#ifndef PI
#define PI 3.14159265f
#endif

#define RADS_TO_RPM                 (60.0f / (2.0f * PI))

/*------------------------------------------------------------------------------
 * 摇杆手感曲线与编码器/惯导标定参数
 *----------------------------------------------------------------------------*/
#define RC_DEADZONE                 5.0f                    // 右摇杆死区 (原始值)
#define RC_MAX_VALUE                660.0f                  // DJI 遥控器单轴量程
#define YAW_EXPO_ALPHA              0.75f                    // 立方曲线权重 [0~1]，越大微调越细腻
#define YAW_MAX_OMEGA               10.0f                   // 满杆最大角速度 (rad/s)
#define YAW_LPF_DT                  0.001f                  // 任务周期 (s)，1ms = 0.001f
#define YAW_LPF_TAU                 0.015f                  // 摇杆一阶低通时间常数 (s)

#define YAW_FRONT_ECD               194                     // 枪口对准车头正前方时的 6020 编码器值
#define YAW_ECD_DIR_SIGN            1.0f                    // 6020 正电流/编码器增加方向与世界系逆时针同向填 1.0f，反向填 -1.0f
#define GIMBAL_IMU_YAW_SIGN         1.0f                    // 云台 IMU Yaw 正方向与世界系逆时针一致填 1.0f，倒装填 -1.0f
#define CHASSIS_IMU_YAW_SIGN        1.0f                    // 底盘 IMU Z 轴陀螺仪正方向与世界系逆时针一致填 1.0f，倒装填 -1.0f
#define VISION_YAW_SIGN             1.0f                    // 视觉上位机 sp_vision_25 下发 yaw 正方向与世界系逆时针一致填 1.0f，反向填 -1.0f
#define ECD_TO_RAD                  (2.0f * PI / 8192.0f)   // 编码器值转弧度系数
#define LEAD_LIMIT                  0.2f                    // 推杆目标超前角限幅 (rad，约 ±11.5°)

/*------------------------------------------------------------------------------
 * 前馈、死区、积分分离与折叠态惯量调度参数
 *----------------------------------------------------------------------------*/
#define GIMBAL_YAW_POS_DEADZONE     0.003f                  // 位置误差无缝死区 (rad，约 ±0.17°)
#define GIMBAL_YAW_POS_ISEP_ERR     0.08f                   // 位置环积分分离误差阈值 (rad，约 4.6°)
#define GIMBAL_YAW_GYRO_LPF_ALPHA   0.6f                    // 底盘陀螺仪 Z 轴一阶低通系数
#define GIMBAL_YAW_GYRO_DEADZONE    0.05f                   // 底盘陀螺仪前馈无缝零漂死区 (rad/s)
#define GIMBAL_YAW_RC_FF_GAIN       1.0f                    // 摇杆角速度前馈系数
#define GIMBAL_YAW_GYRO_FF_GAIN     1.0f                    // 底盘旋转反向摩擦力前馈系数
#define GIMBAL_YAW_POS_FRIC_GAIN    0.20f                   // 静止细调破静摩擦辅助系数
#define GIMBAL_YAW_FRIC_FF_CUR      2500.0f                 // 纯开环库仑动摩擦力前馈电流
#define GIMBAL_YAW_FRIC_FF_RAMP_RPM 3.0f                    // 动摩擦力前馈线性过渡区间 (±rpm)
#define GIMBAL_YAW_FOLD_GAIN_SCALE  0.85f                   // 达妙折叠/过渡态大转动惯量下的反馈增益缩放系数

/*------------------------------------------------------------------------------
 * 电流输出滤波器系数 (fs = 1000Hz)
 *----------------------------------------------------------------------------*/
// 35Hz 二阶陷波滤波器 (f0=35Hz, Q=1.5)：置于总输出端，精准挖掉反馈与前馈中的同步带 28~44Hz 谐振能量
#define GIMBAL_YAW_NOTCH_B0         ( 0.93221456f)
#define GIMBAL_YAW_NOTCH_B1         (-1.81952778f)
#define GIMBAL_YAW_NOTCH_B2         ( 0.93221456f)
#define GIMBAL_YAW_NOTCH_A1         (-1.81952778f)
#define GIMBAL_YAW_NOTCH_A2         ( 0.86442913f)

// 18Hz 二阶巴特沃斯低通滤波器 (fc=18Hz, Q=0.7071)：仅作用于反馈 PID 电流，前馈旁路此低通以消除相位滞后
#define GIMBAL_YAW_LPF_B0           ( 0.0029582685f)
#define GIMBAL_YAW_LPF_B1           ( 0.0059165370f)
#define GIMBAL_YAW_LPF_B2           ( 0.0029582685f)
#define GIMBAL_YAW_LPF_A1           (-1.8403592878f)
#define GIMBAL_YAW_LPF_A2           ( 0.8521923618f)



typedef struct
{
	const motor_measure_t	*gimbal_motor_point;
	pid_type_def			speed_pid;
	int16_t					speed_rpm;			// 反馈转速
	fp32					speed_set;			// 世界系目标转速 (rpm)
	int16_t					give_current;		// 最终下发给 GM6020 的电流
} gimbal_motor_t;

// 云台全部参数与状态
typedef struct
{
	const RC_ctrl_t			*gimbal_remote_point;
	const fp32				*gimbal_ins_angle_point;	// 底盘 IMU 欧拉角
	const fp32				*gimbal_ins_gyro_point;		// 底盘 IMU 角速度

	gimbal_motor_t			gimbal_motor[2];			// [0] yaw，[1] pitch
	pid_type_def			gimbal_yaw_position_pid;
	pid_type_def			gimbal_pitch_position_pid;

	// yaw 多圈累计与相对角
	uint16_t				now_yaw_ecd;
	uint16_t				last_yaw_ecd;
	int32_t					now_yaw_absolutely_ecd;
	fp32					yaw_relatively_angle;		// 相对底盘角度（弧度，逆时针为正，0 = 正前方）

	// yaw 位置环设定量（世界系，弧度）
	fp32					yaw_angle_set;
	fp32					yaw_angle_ins;				// 云台 IMU 当前世界系 yaw，范围 [-PI, PI]
	fp32					yaw_world_gyro_rads;		// 云台 IMU 当前世界系 Z 轴角速度 (rad/s)
	fp32					yaw_pos_out;				// 位置环输出转速 (rpm)，供同拍遥测

	// pitch 位置环设定量（编码器计数）
	fp32					pitch_ecd_set;
	uint16_t				pitch_ecd_now;

	uint8_t					last_mode;					// 上一次底盘模式；仅从 CHASSIS_NO_MOVE 唤醒时重锁目标角
	uint8_t					aimbot_active;				// 1: 当前正由视觉自瞄接管 Yaw 目标角
	uint32_t				last_vision_rx_ms;			// 上一帧视觉 0x0FF 时间戳（用于计算目标角速度前馈）
	fp32					last_vision_yaw;			// 上一帧视觉目标 Yaw 角 (rad)
	fp32					vision_yaw_vel_ff;			// 低通平滑后的视觉目标角速度前馈 (rad/s)

	fp32 yaw_omega_filt;         // 保存摇杆低通滤波状态
	fp32 yaw_omega_cmd;          // 平滑后摇杆角速度指令 (rad/s)
	fp32 yaw_rpm_filt;
	fp32 chassis_gyro_z_filt;    // 底盘陀螺仪 Z 轴滤波状态（下电自动清零）
	fp32 yaw_cur_filt;           // 滤波限幅后的世界系等效电流
	fp32 lpf_x1;                 // 18Hz 二阶巴特沃斯低通滤波器状态（仅滤反馈项）
	fp32 lpf_x2;
	fp32 lpf_y1;
	fp32 lpf_y2;
	fp32 notch_x1;               // 35Hz 二阶陷波滤波器状态（总输出端抗同步带谐振）
	fp32 notch_x2;
	fp32 notch_y1;
	fp32 notch_y2;

} gimbal_para_t;


const fp32 *get_gimbal_yaw_relative_angle_point(void);
uint8_t gimbal_is_active(void);

#endif

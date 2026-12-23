#include "Gimbal_Task.h"
#include "FreeRTOS.h"
#include "task.h"
#include "cmsis_os.h"
#include "INS_task.h"
#include "user_lib.h"
#include "Motor.h"
#include "Shoot.h"
#include "remote_control.h"

#include "vofa.h"

gimbal_para_t gimbal_para;

//const fp32 *get_INS_angle_point(void);
const fp32 *INS_Angle[3];


static void gimbal_init(gimbal_para_t *gimbal_init_point);
fp32 gimbal_rc_to_omega(int16_t rc_raw, fp32 *last_omega);
static void gimbal_feed_back(gimbal_para_t *gimbal_feed_back_point);
static void gimbal_set_control(gimbal_para_t *gimbal_set_control_point);
static void gimbal_control_loop(gimbal_para_t *gimbal_control_loop_point);
static void gimbal_disable(gimbal_para_t *gimbal_disable_point);
fp32 tx[10];
void Gimbal_Task(void const * argument)
{
//	gimbal_para.gimbal_remote_point = get_remote_control_point();
//	gimbal_para.gimbal_motor[0].gimbal_motor_point = get_gimbal_motor_measure_point(0);
//	*INS_Angle = get_INS_angle_point();
	
	gimbal_init(&gimbal_para);
	for(;;)
	{
		gimbal_feed_back(&gimbal_para);

		/* VOFA+ 10通道联合遥测 (1kHz，仅由 Gimbal_Task 发送避免抢占 UART6 DMA)：
		 * tx[0..2]: Yaw 6020  (目标转速, 实际转速, 位置环输出 pos_out)
		 * tx[3..5]: 拨弹 3508 (目标转速, 实际转速, 输出电流)
		 * tx[6..9]: 摩擦轮x2  (轮1目标转速, 轮1实际转速, 轮2实际转速, 轮1输出电流) */
		tx[0] = gimbal_para.gimbal_motor[GIMBAL_YAW_MOTOR].speed_set;
		tx[1] = (fp32)gimbal_para.gimbal_motor[GIMBAL_YAW_MOTOR].gimbal_motor_point->speed_rpm;
		tx[3] = f_TriggerTargetRPM;
		tx[4] = (fp32)get_trigger_motor_measure_point()->speed_rpm;
		tx[5] = (fp32)s_TriggerGiveCurrent;
		tx[6] = FRIC_M1_DIR * f_FricTargetRPM;
		tx[7] = (fp32)get_shoot_motor_measure_point(0)->speed_rpm;
		tx[8] = (fp32)get_shoot_motor_measure_point(1)->speed_rpm;
		tx[9] = (fp32)s_Fric1GiveCurrent;

		vofa_transmit(tx);
		
		if(get_chassis_mode() == CHASSIS_NO_MOVE)
		{
			gimbal_disable(&gimbal_para);
			CAN_cmd_gimbal(0, 0);
			osDelay(1);
			continue;
		}
		gimbal_set_control(&gimbal_para);
		gimbal_control_loop(&gimbal_para);
		
		CAN_cmd_gimbal(	gimbal_para.gimbal_motor[GIMBAL_YAW_MOTOR].give_current,
						gimbal_para.gimbal_motor[1].give_current
						);
//				CAN_cmd_gimbal(30000,0);
		
		osDelay(1);
	}
	
	
	
}


static void gimbal_init(gimbal_para_t *gimbal_init_point)
{
	const fp32 gimbal_yaw_speed_pid[3] = {GIMBAL_YAW_SPEED_KP, GIMBAL_YAW_SPEED_KI, GIMBAL_YAW_SPEED_KD};
	const fp32 gimbal_yaw_position_pid[3] = {GIMBAL_YAW_POSITION_KP, GIMBAL_YAW_POSITION_KI, GIMBAL_YAW_POSITION_KD};

	gimbal_init_point->gimbal_remote_point = get_remote_control_point();
	gimbal_init_point->gimbal_ins_angle_point = get_INS_angle_point();
	gimbal_init_point->gimbal_ins_gyro_point = get_gyro_data_point();
	
	


	gimbal_init_point->gimbal_motor[GIMBAL_YAW_MOTOR].gimbal_motor_point =
		get_gimbal_motor_measure_point(GIMBAL_YAW_MOTOR);

	PID_init(&gimbal_init_point->gimbal_motor[GIMBAL_YAW_MOTOR].speed_pid, PID_POSITION, gimbal_yaw_speed_pid,
				GIMBAL_YAW_SPEED_MAX_OUT, GIMBAL_YAW_SPEED_MAX_IOUT);


	PID_init(&gimbal_init_point->gimbal_yaw_position_pid, PID_POSITION, gimbal_yaw_position_pid,
				GIMBAL_YAW_POSITION_MAX_OUT, GIMBAL_YAW_POSITION_MAX_IOUT);

	
	gimbal_init_point->yaw_angle_ins = gimbal_init_point->gimbal_ins_angle_point[0];
	gimbal_feed_back(gimbal_init_point);
	gimbal_init_point->yaw_angle_set = gimbal_init_point->yaw_angle_ins;

	
}



#define RC_DEADZONE         5.0f    // 摇杆死区
#define RC_MAX_VALUE        660.0f   // DJI 遥控器单轴量程
#define YAW_EXPO_ALPHA      0.6f     // 立方曲线权重 [0~1]，越大微调越细腻
#define YAW_MAX_OMEGA       10.0f     // 满杆最大角速度 (rad/s)，约 258°/s
#define YAW_LPF_DT          0.001f   // 任务周期 (s)，1ms 填 0.001f；10ms 填 0.01f
#define YAW_LPF_TAU         0.015f   // 低通时间常数 (s)，推荐 0.010 ~ 0.020f

/**
 * @brief  摇杆原始值 -> 无缝死区 -> 立方曲线 -> 一阶低通滤波
 * @param  rc_raw      遥控器通道原始值 (-660 ~ +660)
 * @param  last_omega  保存滤波状态的变量指针（放在结构体里，下电时清零）
 * @retval 平滑后的目标角速度 (rad/s)
 */
fp32 gimbal_rc_to_omega(int16_t rc_raw, fp32 *last_omega)
{
    fp32 x = (fp32)rc_raw;
    fp32 u = 0.0f;
	
    // 1. 无缝死区映射
    if (x > RC_DEADZONE)
        u = (x - RC_DEADZONE) / (RC_MAX_VALUE - RC_DEADZONE);
    else if (x < -RC_DEADZONE)
        u = (x + RC_DEADZONE) / (RC_MAX_VALUE - RC_DEADZONE);
    else
        u = 0.0f;

    if (u >  1.0f) u =  1.0f;
    if (u < -1.0f) u = -1.0f;

    // 2. 立方手感曲线
    fp32 y = (1.0f - YAW_EXPO_ALPHA) * u + YAW_EXPO_ALPHA * u * u * u;
    fp32 omega_raw = y * YAW_MAX_OMEGA;

    // 3. 一阶低通滤波
    fp32 beta = YAW_LPF_DT / (YAW_LPF_TAU + YAW_LPF_DT);
    *last_omega += beta * (omega_raw - *last_omega);

    // 4. 松手截尾归零（防止浮点无限衰减造成极慢漂移）
    if (u == 0.0f && *last_omega > -0.001f && *last_omega < 0.001f)
        *last_omega = 0.0f;

    return *last_omega;
}

#define YAW_FRONT_ECD      194     // 改成你枪口对准车头正前方时的实际 ecd 值
#define YAW_ECD_DIR_SIGN   1.0f     // 顺时针转云台 ecd 减小填 1.0f，增大填 -1.0f
#define ECD_TO_RAD         (2.0f * PI / 8192.0f)

static void gimbal_feed_back(gimbal_para_t *gimbal_feed_back_point)
{
	
//	fp32 chassis_yaw  = INS_Angle[0];   // rad
//	fp32 chassis_gyro = INS_Gyro[2];    // rad/s (来自 get_gyro_data_point())get_accel_data_point

// 2. 算云台相对底盘角度 (rad, [-PI, PI])
	uint16_t now_ecd = gimbal_feed_back_point->gimbal_motor[0].gimbal_motor_point->ecd;
	fp32 yaw_rel = rad_format((fp32)((int32_t)now_ecd - YAW_FRONT_ECD) * ECD_TO_RAD);
	gimbal_feed_back_point->yaw_relatively_angle = yaw_rel;
	
// 3. 合成云台世界系当前角度 (rad, [-PI, PI])
	fp32 yaw_world_now = rad_format(gimbal_feed_back_point->gimbal_ins_angle_point[0] + YAW_ECD_DIR_SIGN * yaw_rel);
	gimbal_feed_back_point->yaw_angle_ins = yaw_world_now;
	
	
	
	gimbal_feed_back_point->gimbal_motor[0].speed_rpm = gimbal_feed_back_point->gimbal_motor[0].gimbal_motor_point->speed_rpm;
	
}

#define LEAD_LIMIT 0.2f
static void gimbal_set_control(gimbal_para_t *gimbal_set_control_point)
{
	const RC_ctrl_t *rc = gimbal_set_control_point->gimbal_remote_point;
	chassis_mode_e mode = get_chassis_mode();
	fp32 vyaw = -rc->rc.ch[GIMBAL_YAW_CHANNEL];
	fp32 vpitch = rc->rc.ch[GIMBAL_PITCH_CHANNEL];

	if(mode == CHASSIS_HEADLESS || mode == CHASSIS_NORMAL || mode == CHASSIS_RECENTER)
	{
		// 无头 / 普通 / 回中模式统一：
		//   云台 yaw 锁定在 IMU 绝对角度（世界系），右摇杆叠加增量
		//   切入该模式时先对齐当前角度，避免设定值突变导致甩头
		if(gimbal_set_control_point->last_mode != mode)
		{
			gimbal_set_control_point->yaw_angle_set = gimbal_set_control_point->yaw_angle_ins;
		}
		fp32 omega_cmd = gimbal_rc_to_omega(-gimbal_set_control_point->gimbal_remote_point->rc.ch[0], &gimbal_set_control_point->yaw_omega_filt);
		gimbal_set_control_point->yaw_omega_cmd = omega_cmd;
		gimbal_set_control_point->yaw_angle_set = rad_format(gimbal_set_control_point->yaw_angle_set + omega_cmd * YAW_LPF_DT);
		
		
		
		if (omega_cmd != 0.0f)
{
    fp32 lead = rad_format(gimbal_set_control_point->yaw_angle_set - gimbal_set_control_point->yaw_angle_ins);
    if (lead >  LEAD_LIMIT) gimbal_set_control_point->yaw_angle_set = rad_format(gimbal_set_control_point->yaw_angle_ins + LEAD_LIMIT);
    else if (lead < -LEAD_LIMIT) gimbal_set_control_point->yaw_angle_set = rad_format(gimbal_set_control_point->yaw_angle_ins - LEAD_LIMIT);
}
	}
	else
	{
		// 断电模式：设定值跟随当前值，重新上电时不会突然甩头
		gimbal_set_control_point->yaw_angle_set = gimbal_set_control_point->yaw_angle_ins;
		gimbal_set_control_point->yaw_omega_filt = 0.0f;
		gimbal_set_control_point->yaw_omega_cmd  = 0.0f;
	}
	
	gimbal_set_control_point->last_mode = mode;

}




static void gimbal_control_loop(gimbal_para_t *gimbal_control_loop_point)
{
	// yaw 位置环：所有非断电模式统一用 IMU 绝对角度（世界系）
	
//		fp32 yaw_ins = gimbal_control_loop_point->yaw_angle_ins;
//		while(yaw_ins - gimbal_control_loop_point->yaw_angle_set >  PI) yaw_ins -= 2.0f * PI;
//		while(yaw_ins - gimbal_control_loop_point->yaw_angle_set < -PI) yaw_ins += 2.0f * PI;
//		gimbal_control_loop_point->yaw_angle_ins = yaw_ins;
		
		fp32 err = rad_format(gimbal_control_loop_point->yaw_angle_set - gimbal_control_loop_point->yaw_angle_ins);
//		if (err > -0.002f && err < 0.002f) err = 0.0f;//微小误差死区
		
		
		if (err > 0.003f)       err -= 0.003f;
		else if (err < -0.003f) err += 0.003f;
		else                    err = 0.0f;
		
		// 推摇杆期间或大误差期间清零位置环积分，彻底防止转动过程积分饱和导致松手回转
		if (gimbal_control_loop_point->yaw_omega_cmd != 0.0f || err > 0.08f || err < -0.08f)
		{
			gimbal_control_loop_point->gimbal_yaw_position_pid.Iout = 0.0f;
		}
		fp32 pos_out = PID_calc(&gimbal_control_loop_point->gimbal_yaw_position_pid, 0, err);
		
		
		
		static fp32 gyro_z_filt = 0.0f;
gyro_z_filt += 0.6f * (gimbal_control_loop_point->gimbal_ins_gyro_point[2] - gyro_z_filt);
		
fp32 gyro_ff = (gyro_z_filt > 0.05f || gyro_z_filt < -0.05f) ? gyro_z_filt : 0.0f;//陀螺仪前馈死区
		
fp32 ff_rpm = (1.0f * gimbal_control_loop_point->yaw_omega_cmd
             - 1.0f * gyro_ff) * (60.0f / (2.0f * PI));
		
//fp32 ff_rpm  = (1.2f * gimbal_control_loop_point->yaw_omega_cmd
//              - 1.6f * gimbal_control_loop_point->gimbal_ins_gyro_point[2]) * (60.0f / (2.0f * PI));
gimbal_control_loop_point->gimbal_motor[GIMBAL_YAW_MOTOR].speed_set =
    YAW_ECD_DIR_SIGN * (pos_out + ff_rpm);
		
		tx[2] = pos_out;
		
		
		
//		gimbal_control_loop_point->gimbal_motor[GIMBAL_YAW_MOTOR].speed_set =
//			PID_calc(&gimbal_control_loop_point->gimbal_yaw_position_pid, 0, err);
	

	// pitch 位置环
//	gimbal_control_loop_point->gimbal_motor[GIMBAL_PITCH_MOTOR].speed_set =
//		PID_calc(&gimbal_control_loop_point->gimbal_pitch_position_pid,
//					gimbal_control_loop_point->pitch_ecd_now,
//					gimbal_control_loop_point->pitch_ecd_set);

	// 速度环
	
//gimbal_control_loop_point->yaw_rpm_filt += 0.4f * ((fp32)gimbal_control_loop_point->gimbal_motor[0].speed_rpm - gimbal_control_loop_point->yaw_rpm_filt);
//	
//	gimbal_control_loop_point->gimbal_motor[0].give_current = PID_calc(&gimbal_control_loop_point->gimbal_motor[0].speed_pid,
//						gimbal_control_loop_point->yaw_rpm_filt,
//						gimbal_control_loop_point->gimbal_motor[0].speed_set);
//	for(int i = 0; i < 2; i++)
//	{
//		gimbal_control_loop_point->gimbal_motor[i].give_current =
//			PID_calc(&gimbal_control_loop_point->gimbal_motor[i].speed_pid,
//						gimbal_control_loop_point->gimbal_motor[i].speed_rpm,
//						gimbal_control_loop_point->gimbal_motor[i].speed_set);
//	}
	fp32 raw_cur = PID_calc(&gimbal_control_loop_point->gimbal_motor[0].speed_pid,
							gimbal_control_loop_point->gimbal_motor[0].speed_rpm,
							gimbal_control_loop_point->gimbal_motor[0].speed_set);

	// 纯开环动摩擦力前馈（只依赖 ff_rpm，不走反馈环，避免激发 35Hz 啸叫）：
	// 缩窄过渡区间到 ±3 rpm，慢推右摇杆立刻破静摩擦不卡顿，同时压掉小陀螺稳态拖尾
	fp32 ff_motor_rpm = YAW_ECD_DIR_SIGN * ff_rpm;
	fp32 fric_ff = 0.0f;
	if (ff_motor_rpm > 3.0f)        fric_ff =  2500.0f;
	else if (ff_motor_rpm < -3.0f)  fric_ff = -2500.0f;
	else                            fric_ff = (2500.0f / 3.0f) * ff_motor_rpm;
	raw_cur += fric_ff;

	// 35Hz 二阶陷波滤波器 (fs=1000Hz, f0=35Hz, Q=1.5)：精准挖掉同步带 28~44Hz 爆振发声，不掉低频刚度
	const fp32 b0 =  0.93221456f;
	const fp32 b1 = -1.81952778f;
	const fp32 b2 =  0.93221456f;
	const fp32 a1 = -1.81952778f;
	const fp32 a2 =  0.86442913f;

	fp32 notch_cur = b0 * raw_cur
				   + b1 * gimbal_control_loop_point->notch_x1
				   + b2 * gimbal_control_loop_point->notch_x2
				   - a1 * gimbal_control_loop_point->notch_y1
				   - a2 * gimbal_control_loop_point->notch_y2;

	gimbal_control_loop_point->notch_x2 = gimbal_control_loop_point->notch_x1;
	gimbal_control_loop_point->notch_x1 = raw_cur;
	gimbal_control_loop_point->notch_y2 = gimbal_control_loop_point->notch_y1;
	gimbal_control_loop_point->notch_y1 = notch_cur;

	// 18Hz 二阶巴特沃斯低通滤波器 (fs=1000Hz, fc=18Hz, Q=0.7071)：
	// 0~3Hz 增益 1.0 且相位滞后仅 9°，35~50Hz 衰减 4~8 倍，配合陷波器允许拉高 SPEED_KP 不发声
	const fp32 lb0 =  0.0029582685f;
	const fp32 lb1 =  0.0059165370f;
	const fp32 lb2 =  0.0029582685f;
	const fp32 la1 = -1.8403592878f;
	const fp32 la2 =  0.8521923618f;

	fp32 lpf_cur = lb0 * notch_cur
				 + lb1 * gimbal_control_loop_point->lpf_x1
				 + lb2 * gimbal_control_loop_point->lpf_x2
				 - la1 * gimbal_control_loop_point->lpf_y1
				 - la2 * gimbal_control_loop_point->lpf_y2;

	gimbal_control_loop_point->lpf_x2 = gimbal_control_loop_point->lpf_x1;
	gimbal_control_loop_point->lpf_x1 = notch_cur;
	gimbal_control_loop_point->lpf_y2 = gimbal_control_loop_point->lpf_y1;
	gimbal_control_loop_point->lpf_y1 = lpf_cur;

	gimbal_control_loop_point->yaw_cur_filt = lpf_cur;
	if (gimbal_control_loop_point->yaw_cur_filt >  GIMBAL_YAW_SPEED_MAX_OUT)
		gimbal_control_loop_point->yaw_cur_filt =  GIMBAL_YAW_SPEED_MAX_OUT;
	else if (gimbal_control_loop_point->yaw_cur_filt < -GIMBAL_YAW_SPEED_MAX_OUT)
		gimbal_control_loop_point->yaw_cur_filt = -GIMBAL_YAW_SPEED_MAX_OUT;

	gimbal_control_loop_point->gimbal_motor[0].give_current = (int16_t)gimbal_control_loop_point->yaw_cur_filt;
}
static void gimbal_disable(gimbal_para_t *gimbal_disable_point)
{
	for(int i = 0; i < 2; i++)
	{
		PID_clear(&gimbal_disable_point->gimbal_motor[i].speed_pid);
		gimbal_disable_point->gimbal_motor[i].give_current = 0;
	}
	PID_clear(&gimbal_disable_point->gimbal_yaw_position_pid);
	PID_clear(&gimbal_disable_point->gimbal_pitch_position_pid);
	
    gimbal_para.gimbal_motor[GIMBAL_YAW_MOTOR].give_current = 0;
	
//    gimbal_para.yaw_angle_set = gimbal_para.yaw_angle_ins;
    gimbal_disable_point->yaw_omega_filt = 0.0f;
    gimbal_disable_point->yaw_omega_cmd  = 0.0f;
	
//	gimbal_disable_point->pitch_ecd_set = gimbal_disable_point->pitch_ecd_now;
	gimbal_disable_point->yaw_angle_set = gimbal_disable_point->yaw_angle_ins;
	gimbal_disable_point->last_mode = CHASSIS_NO_MOVE;
	gimbal_disable_point->yaw_rpm_filt = 0.0f;
	gimbal_disable_point->yaw_cur_filt = 0.0f;
	gimbal_disable_point->notch_x1 = 0.0f;
	gimbal_disable_point->notch_x2 = 0.0f;
	gimbal_disable_point->notch_y1 = 0.0f;
	gimbal_disable_point->notch_y2 = 0.0f;
	gimbal_disable_point->lpf_x1 = 0.0f;
	gimbal_disable_point->lpf_x2 = 0.0f;
	gimbal_disable_point->lpf_y1 = 0.0f;
	gimbal_disable_point->lpf_y2 = 0.0f;
}

const fp32 *get_gimbal_yaw_relative_angle_point(void)
{
	return &gimbal_para.yaw_relatively_angle;
}

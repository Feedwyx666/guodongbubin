#include "Gimbal_Task.h"
#include "FreeRTOS.h"
#include "task.h"
#include "cmsis_os.h"
#include "INS_task.h"
#include "CAN_receive.h"
#include "Shoot.h"
#include "remote_control.h"

/* 云台 C 板双板通信桥接任务（复用原 Gimbal_Task，1kHz）：
 * - 每 1ms 通过云台 CAN1 (0x301) 向底盘 CAN2 发送云台惯导绝对 Yaw 角与 Z 轴角速度；
 * - 每 5ms 通过云台 CAN1 (0x302) 向底盘 CAN2 发送遥控器通道、急停/拨杆/惯导就绪/摩擦轮就绪标志与心跳。
 *   底盘 C 板据此执行 1kHz Yaw 绝对自稳、麦轮底盘控制和拨弹联锁。 */

static fp32 gimbal_yaw_rel_dummy = 0.0f;

void Gimbal_Task(void const * argument)
{
	const fp32 *ins_angle = get_INS_angle_point();
	const fp32 *ins_gyro  = get_gyro_data_point();
	uint8_t div_cnt = 0;
	uint8_t tx_seq = 0;

	(void)argument;
	osDelay(50);

	for (;;)
	{
		/* 1. 1kHz 高速发送云台世界系绝对 Yaw 与 Z 轴角速度 (0x301) */
		CAN_send_gimbal_imu(ins_angle[INS_YAW_ADDRESS_OFFSET],
							ins_gyro[INS_GYRO_Z_ADDRESS_OFFSET]);

		/* 2. 200Hz 发送遥控器数据、状态标志与滚动心跳 (0x302) */
		div_cnt++;
		if (div_cnt >= 5)
		{
			div_cnt = 0;
			const RC_ctrl_t *rc = get_remote_control_point();
			uint8_t safe_stop = (rc == NULL
								 || rc_is_lost()
								 || RC_data_is_error()
								 || rc->rc.s[GLOBAL_STOP_CHANNEL] == RC_SW_DOWN) ? 1u : 0u;

			uint8_t flags = 0;
			if (safe_stop)
				flags |= UP_FLAG_SAFE_STOP_BIT;
			if (rc != NULL)
			{
				flags |= (uint8_t)(((uint8_t)rc->rc.s[0] & 0x03u) << UP_FLAG_S0_SHIFT);
				flags |= (uint8_t)(((uint8_t)rc->rc.s[1] & 0x03u) << UP_FLAG_S1_SHIFT);
			}
			if (get_INS_cali_done())
				flags |= UP_FLAG_IMU_READY_BIT;
			if (!safe_stop && b_FricReady)
				flags |= UP_FLAG_FRIC_READY_BIT;

			int16_t ch0 = (rc != NULL && !safe_stop) ? rc->rc.ch[0] : 0;
			int16_t ch2 = (rc != NULL && !safe_stop) ? rc->rc.ch[2] : 0;
			int16_t ch3 = (rc != NULL && !safe_stop) ? rc->rc.ch[3] : 0;

			CAN_send_gimbal_rc_state(ch0, ch2, ch3, flags, tx_seq++);
		}

		osDelay(1);
	}
}

const fp32 *get_gimbal_yaw_relative_angle_point(void)
{
	return &gimbal_yaw_rel_dummy;
}

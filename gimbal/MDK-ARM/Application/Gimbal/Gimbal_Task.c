#include "Gimbal_Task.h"
#include "FreeRTOS.h"
#include "task.h"
#include "cmsis_os.h"
#include "INS_task.h"
#include "CAN_receive.h"
#include "Shoot.h"
#include "dm_task.h"
#include "remote_control.h"

/* 云台 C 板双板通信桥接任务（200Hz 严格周期 osDelayUntil）：
 * - 1kHz 云台惯导帧 (0x301) 已移入 INS_task 姿态解算完成后事件驱动直发，消除跨任务轮询抖动与撕裂读取；
 * - 本任务每 5ms (200Hz) 通过云台 CAN1 (0x302) 向底盘 CAN2 发送遥控器通道、急停/拨杆/惯导就绪/摩擦轮就绪/达妙折叠状态与滚动心跳。 */

static fp32 gimbal_yaw_rel_dummy = 0.0f;

void Gimbal_Task(void const * argument)
{
    uint8_t tx_seq = 0u;
    uint8_t vision_fb_div = 0u;

    (void)argument;
    osDelay(20);

    uint32_t prev_wake_tick = osKernelSysTick();

    for (;;)
    {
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
        if (dm_lift_state != DM_STATE_UP)
            flags |= UP_FLAG_DM_FOLDED_BIT;

        int16_t ch0 = (rc != NULL && !safe_stop) ? rc->rc.ch[0] : 0;
        int16_t ch2 = (rc != NULL && !safe_stop) ? rc->rc.ch[2] : 0;
        int16_t ch3 = (rc != NULL && !safe_stop) ? rc->rc.ch[3] : 0;

        CAN_send_gimbal_rc_state(ch0, ch2, ch3, flags, tx_seq++);

        /* 40Hz 上报弹速与自瞄开关状态 (0x101) 给视觉上位机 sp_vision_25：右拨杆上档 (s[0]==RC_SW_UP) 为 auto_aim */
        vision_fb_div++;
        if (vision_fb_div >= 5u)
        {
            vision_fb_div = 0u;
            uint8_t aimbot_mode = (!safe_stop && rc != NULL && rc->rc.s[GLOBAL_STOP_CHANNEL] == RC_SW_UP) ? 1u : 0u;
            CAN_cmd_vision_feedback(VISION_DEFAULT_BULLET_SPEED, aimbot_mode, 2u, 0.0f);
        }

        osDelayUntil(&prev_wake_tick, 5u);
    }
}

const fp32 *get_gimbal_yaw_relative_angle_point(void)
{
    return &gimbal_yaw_rel_dummy;
}

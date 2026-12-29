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
 * - DR16 接收机接在底盘 C 板 USART3，由底盘以 200Hz 经 0x303 转发给云台；
 * - 1kHz 云台惯导帧 (0x301) 与 500Hz 视觉四元数帧 (0x100) 由 INS_task 事件驱动直发；
 * - 本任务每 5ms (200Hz) 通过云台 CAN1 (0x302) 向底盘 CAN2 发送云台状态（惯导就绪/摩擦轮就绪/达妙折叠态/急停回显）与滚动心跳，
 *   并以 40Hz 通过 0x101 向视觉上位机上报弹速与自瞄开关状态。 */

static fp32 gimbal_yaw_rel_dummy = 0.0f;

void Gimbal_Task(void const * argument)
{
    uint8_t tx_seq = 0u;
    uint8_t vision_fb_div = 0u;
    chassis_board_rx_t down_snap;

    (void)argument;
    osDelay(20);

    uint32_t prev_wake_tick = osKernelSysTick();

    for (;;)
    {
        get_chassis_board_rx_snapshot(&down_snap);
        uint8_t safe_stop = (board_down_rc_is_lost()
                             || down_snap.safe_stop
                             || down_snap.s0 == RC_SW_DOWN) ? 1u : 0u;

        uint8_t flags = 0u;
        if (safe_stop)
            flags |= UP_FLAG_SAFE_STOP_BIT;
        flags |= (uint8_t)(((uint8_t)down_snap.s0 & 0x03u) << UP_FLAG_S0_SHIFT);
        flags |= (uint8_t)(((uint8_t)down_snap.s1 & 0x03u) << UP_FLAG_S1_SHIFT);
        if (get_INS_cali_done())
            flags |= UP_FLAG_IMU_READY_BIT;
        if (!safe_stop && b_FricReady)
            flags |= UP_FLAG_FRIC_READY_BIT;
        if (dm_lift_state != DM_STATE_UP)
            flags |= UP_FLAG_DM_FOLDED_BIT;

        CAN_send_gimbal_rc_state(0, 0, 0, flags, tx_seq++);

        /* 40Hz 上报弹速与自瞄开关状态 (0x101) 给视觉上位机 sp_vision_25：底盘转发的右拨杆上档 (s0==RC_SW_UP) 为 auto_aim */
        vision_fb_div++;
        if (vision_fb_div >= 5u)
        {
            vision_fb_div = 0u;
            uint8_t aimbot_mode = (!safe_stop && down_snap.s0 == RC_SW_UP) ? 1u : 0u;
            CAN_cmd_vision_feedback(VISION_DEFAULT_BULLET_SPEED, aimbot_mode, 2u, 0.0f);
        }

        osDelayUntil(&prev_wake_tick, 5u);
    }
}

const fp32 *get_gimbal_yaw_relative_angle_point(void)
{
    return &gimbal_yaw_rel_dummy;
}

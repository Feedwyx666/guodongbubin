#include "dm4310_drv.h"
#include "dm_task.h"
#include "INS_task.h"
#include "FreeRTOS.h"
#include "task.h"
#include "cmsis_os.h"
#include "math.h"
#include "user_lib.h"
#include "remote_control.h"

typedef enum
{
    DM_CH4_IDLE = 0,
    DM_CH4_HOLDING,
    DM_CH4_WAIT_RELEASE
} dm_ch4_state_e;

motor_t dm_motor_4340, dm_motor_4310;
fp32 theta = 0.0f;
volatile dm_lift_state_e dm_lift_state = DM_STATE_DISABLED;
volatile fp32 dm_pitch_offset = 0.0f;
const RC_ctrl_t *pm_GimbalRCPoint = NULL;

static dm_ch4_state_e ch4_state = DM_CH4_IDLE;
static uint16_t ch4_hold_ms = 0;

static fp32 dm_clamp(fp32 val, fp32 min_val, fp32 max_val)
{
    if (val > max_val) return max_val;
    if (val < min_val) return min_val;
    return val;
}

static uint8_t dm_is_safe_stop(const RC_ctrl_t *rc)
{
    if (rc == NULL)
        return 1;
    if (rc_is_lost() || RC_data_is_error())
        return 1;
    if (rc->rc.s[GLOBAL_STOP_CHANNEL] == RC_SW_DOWN)
        return 1;
    return 0;
}

/* 检测 rc.ch[4] 负方向长按超过 300ms，返回 1 表示触发一次升降切换 */
static uint8_t dm_check_ch4_toggle(const RC_ctrl_t *rc)
{
    int16_t ch4 = rc->rc.ch[SHOOT_CONTROL_CHANNEL];
    uint8_t triggered = 0;

    switch (ch4_state)
    {
        case DM_CH4_IDLE:
            ch4_hold_ms = 0;
            if (ch4 < DM_CH4_HOLD_THRES)
            {
                ch4_state = DM_CH4_HOLDING;
            }
            break;

        case DM_CH4_HOLDING:
            if (ch4 >= DM_CH4_HOLD_THRES)
            {
                ch4_state = DM_CH4_IDLE;
                ch4_hold_ms = 0;
            }
            else
            {
                ch4_hold_ms += DM_CTRL_PERIOD_MS;
                if (ch4_hold_ms >= DM_CH4_HOLD_MS)
                {
                    triggered = 1;
                    ch4_state = DM_CH4_WAIT_RELEASE;
                }
            }
            break;

        case DM_CH4_WAIT_RELEASE:
            if (ch4 > DM_CH4_RELEASE_THRES)
            {
                ch4_state = DM_CH4_IDLE;
                ch4_hold_ms = 0;
            }
            break;

        default:
            ch4_state = DM_CH4_IDLE;
            ch4_hold_ms = 0;
            break;
    }

    return triggered;
}

/* 根据右摇杆上下 (rc.ch[1]) 增量调整 Pitch 偏移角（限幅 ±20°），返回当前 Pitch 速度前馈 */
static fp32 dm_update_pitch_offset(const RC_ctrl_t *rc)
{
    int16_t raw = rc->rc.ch[GIMBAL_PITCH_CHANNEL];
    fp32 pitch_vel = 0.0f;

    if (raw > DM_PITCH_RC_DEADZONE || raw < -DM_PITCH_RC_DEADZONE)
    {
        pitch_vel = DM_PITCH_DIR * ((fp32)raw / 660.0f) * DM_PITCH_MAX_VEL;
        dm_pitch_offset = dm_clamp(dm_pitch_offset + pitch_vel * DM_CTRL_DT,
                                   -DM_PITCH_LIMIT_RAD, DM_PITCH_LIMIT_RAD);
        if ((dm_pitch_offset >= DM_PITCH_LIMIT_RAD && pitch_vel > 0.0f) ||
            (dm_pitch_offset <= -DM_PITCH_LIMIT_RAD && pitch_vel < 0.0f))
        {
            pitch_vel = 0.0f;
        }
    }

    return pitch_vel;
}

/* 平滑将 Pitch 偏移角斜坡过渡到指定目标角 target_rad，返回速度前馈 */
static fp32 dm_ramp_pitch_to(fp32 target_rad, fp32 vel_max)
{
    fp32 step = vel_max * DM_CTRL_DT;
    fp32 pitch_vel = 0.0f;

    if (target_rad - dm_pitch_offset > step)
    {
        dm_pitch_offset += step;
        pitch_vel = vel_max;
    }
    else if (target_rad - dm_pitch_offset < -step)
    {
        dm_pitch_offset -= step;
        pitch_vel = -vel_max;
    }
    else
    {
        dm_pitch_offset = target_rad;
        pitch_vel = 0.0f;
    }

    return pitch_vel;
}

/* 下关节斜坡升降 + 上关节同拍反相跟踪并叠加 Pitch 偏移角（可选云台 IMU 绝对水平自稳） */
static void dm_sync_move_to(fp32 lift_goal, fp32 *lift_pos_set, fp32 pitch_vel_cmd, uint8_t allow_imu_stab)
{
    fp32 goal = dm_clamp(lift_goal, DM_4340_POS_MIN, DM_4340_POS_MAX);
    fp32 step = DM_LIFT_VEL * DM_CTRL_DT;
    fp32 lift_vel_cmd = 0.0f;

    if (goal - *lift_pos_set > step)
    {
        *lift_pos_set += step;
        lift_vel_cmd = DM_LIFT_VEL;
    }
    else if (goal - *lift_pos_set < -step)
    {
        *lift_pos_set -= step;
        lift_vel_cmd = -DM_LIFT_VEL;
    }
    else
    {
        *lift_pos_set = goal;
        lift_vel_cmd = 0.0f;
    }

    fp32 imu_corr = 0.0f;
#if DM_PITCH_IMU_STAB_ENABLE
    if (allow_imu_stab && get_INS_cali_done())
    {
        const fp32 *ins_angle = get_INS_angle_point();
        fp32 pitch_err = dm_pitch_offset - DM_PITCH_IMU_SIGN * ins_angle[INS_PITCH_ADDRESS_OFFSET];
        imu_corr = dm_clamp(DM_PITCH_IMU_KP * pitch_err, -DM_PITCH_IMU_MAX_CORR, DM_PITCH_IMU_MAX_CORR);
    }
#else
    (void)allow_imu_stab;
#endif

    fp32 upper_pos_cmd = dm_clamp(-dm_motor_4340.para.pos + dm_pitch_offset + imu_corr, DM_4310_POS_MIN, DM_4310_POS_MAX);
    fp32 upper_vel_cmd = -dm_motor_4340.para.vel + pitch_vel_cmd;

    mit_ctrl(&hcan2, dm_motor_4340.id, *lift_pos_set, lift_vel_cmd,  DM_4340_KP, DM_4340_KD, DM_4340_TFF);
    mit_ctrl(&hcan2, dm_motor_4310.id, upper_pos_cmd, upper_vel_cmd, DM_4310_KP, DM_4310_KD, DM_4310_TFF);
}

void DM_Motor_Task(void const * argument)
{
    fp32 lift_pos_set  = 0.0f;
    fp32 upper_pos_set = 0.0f;
    uint32_t sync_timer_ms = 0;

    dm_motor_4310.id = 1;           // 上关节 4310: CAN_ID = 1, MST_ID = 0x11
    dm_motor_4310.ctrl.mode = 0;    // 0: MIT 模式

    dm_motor_4340.id = 2;           // 下关节 4340: CAN_ID = 2, MST_ID = 0x12
    dm_motor_4340.ctrl.mode = 0;    // 0: MIT 模式

    osDelay(500);
    pm_GimbalRCPoint = get_remote_control_point();

    /* 上电先发失能帧获取初始绝对位置反馈，避免首帧猛甩 */
    dm4310_disable(&hcan2, &dm_motor_4310);
    dm4310_disable(&hcan2, &dm_motor_4340);
    dm_lift_state = DM_STATE_DISABLED;
    osDelay(20);

    for (;;)
    {
        pm_GimbalRCPoint = get_remote_control_point();

        /* 最高优先级安全仲裁：遥控器下电、断联或数据异常 -> 强制回到失能态 */
        if (dm_is_safe_stop(pm_GimbalRCPoint))
        {
            dm_lift_state = DM_STATE_DISABLED;
        }

        switch (dm_lift_state)
        {
            case DM_STATE_DISABLED:
                ch4_state = DM_CH4_IDLE;
                ch4_hold_ms = 0;
                dm_pitch_offset = 0.0f;

                if (dm_is_safe_stop(pm_GimbalRCPoint))
                {
                    /* 持续失能并同步当前位置反馈 */
                    dm4310_disable(&hcan2, &dm_motor_4310);
                    dm4310_disable(&hcan2, &dm_motor_4340);
                    lift_pos_set  = dm_motor_4340.para.pos;
                    upper_pos_set = dm_motor_4310.para.pos;
                    sync_timer_ms = 0;
                }
                else
                {
                    /* 退出急停：对齐当前角度并使能，进入上关节初始同步阶段 */
                    lift_pos_set  = dm_clamp(dm_motor_4340.para.pos, DM_4340_POS_MIN, DM_4340_POS_MAX);
                    upper_pos_set = dm_clamp(dm_motor_4310.para.pos, DM_4310_POS_MIN, DM_4310_POS_MAX);
                    sync_timer_ms = 0;

                    dm4310_enable(&hcan2, &dm_motor_4310);
                    dm4310_enable(&hcan2, &dm_motor_4340);
                    dm_lift_state = DM_STATE_SYNC_UPPER;
                }
                break;

            case DM_STATE_SYNC_UPPER:
            {
                /* 阶段 1：下关节 4340 保持不动，先把上关节 4310 缓慢同步到 -pos_4340（水平） */
                fp32 upper_target = dm_clamp(-dm_motor_4340.para.pos, DM_4310_POS_MIN, DM_4310_POS_MAX);
                fp32 step = DM_SYNC_VEL * DM_CTRL_DT;
                fp32 upper_vel_cmd = 0.0f;

                if (upper_target - upper_pos_set > step)
                {
                    upper_pos_set += step;
                    upper_vel_cmd = DM_SYNC_VEL;
                }
                else if (upper_target - upper_pos_set < -step)
                {
                    upper_pos_set -= step;
                    upper_vel_cmd = -DM_SYNC_VEL;
                }
                else
                {
                    upper_pos_set = upper_target;
                    upper_vel_cmd = 0.0f;
                }

                mit_ctrl(&hcan2, dm_motor_4340.id, lift_pos_set,  0.0f,          DM_4340_KP, DM_4340_KD, DM_4340_TFF);
                mit_ctrl(&hcan2, dm_motor_4310.id, upper_pos_set, upper_vel_cmd, DM_4310_KP, DM_4310_KD, DM_4310_TFF);

                sync_timer_ms += DM_CTRL_PERIOD_MS;
                if ((fabsf(upper_target - upper_pos_set) < 0.01f
                     && fabsf(upper_target - dm_motor_4310.para.pos) < DM_SYNC_ALIGN_ERR)
                    || sync_timer_ms >= DM_SYNC_TIMEOUT_MS)
                {
                    /* 对齐完成，默认进入抬升位置（云台在上，-PI/2） */
                    lift_pos_set = dm_clamp(dm_motor_4340.para.pos, DM_4340_POS_MIN, DM_4340_POS_MAX);
                    dm_lift_state = DM_STATE_UP;
                }
                break;
            }

            case DM_STATE_DOWN:
            {
                /* 折叠/下降过程：先低头再折叠、全程保持朝下偏置、到底回 0° 水平锁定 */
                fp32 pitch_vel = 0.0f;
                if (dm_pitch_offset < 0.0f)
                {
                    pitch_vel = dm_ramp_pitch_to(DM_FOLD_PITCH_DOWN_RAD, DM_PITCH_RESET_VEL);
                    dm_sync_move_to(lift_pos_set, &lift_pos_set, pitch_vel, 0);
                }
                else if (dm_motor_4340.para.pos < DM_DOWN_ARRIVE_POS || fabsf(lift_pos_set - DM_LIFT_POS_DOWN) > DM_POS_SET_ARRIVE_ERR)
                {
                    pitch_vel = dm_ramp_pitch_to(DM_FOLD_PITCH_DOWN_RAD, DM_PITCH_RESET_VEL);
                    dm_sync_move_to(DM_LIFT_POS_DOWN, &lift_pos_set, pitch_vel, 0);
                }
                else
                {
                    pitch_vel = dm_ramp_pitch_to(0.0f, DM_PITCH_MAX_VEL);
                    dm_sync_move_to(DM_LIFT_POS_DOWN, &lift_pos_set, pitch_vel, 0);
                }

                if (dm_check_ch4_toggle(pm_GimbalRCPoint))
                {
                    dm_lift_state = DM_STATE_UP;
                }
                break;
            }

            case DM_STATE_UP:
            {
                /* 抬升位置：到达最高处 (-PI/2) 后才解锁右摇杆 ±20° Pitch 调节与云台 IMU 水平自稳 */
                fp32 pitch_vel = 0.0f;
                uint8_t at_top = (fabsf(dm_motor_4340.para.pos - DM_LIFT_POS_UP) <= DM_UP_ARRIVE_ERR
                                  && fabsf(lift_pos_set - DM_LIFT_POS_UP) < DM_POS_SET_ARRIVE_ERR);
                if (at_top)
                {
                    pitch_vel = dm_update_pitch_offset(pm_GimbalRCPoint);
                }
                else
                {
                    pitch_vel = dm_ramp_pitch_to(0.0f, DM_PITCH_MAX_VEL);
                }

                dm_sync_move_to(DM_LIFT_POS_UP, &lift_pos_set, pitch_vel, at_top);
                if (dm_check_ch4_toggle(pm_GimbalRCPoint))
                {
                    dm_lift_state = DM_STATE_DOWN;
                }
                break;
            }

            default:
                dm_lift_state = DM_STATE_DISABLED;
                break;
        }

        theta = rad_format(dm_motor_4310.para.pos + dm_motor_4340.para.pos);
        osDelay(DM_CTRL_PERIOD_MS);
    }
}

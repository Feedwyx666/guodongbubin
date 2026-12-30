#include "dm4310_drv.h"
#include "dm_task.h"
#include "INS_task.h"
#include "FreeRTOS.h"
#include "task.h"
#include "cmsis_os.h"
#include "math.h"
#include "user_lib.h"
#include "remote_control.h"
#include "CAN_receive.h"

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
static fp32 vel_4340_filt = 0.0f;
static fp32 imu_pitch_corr = 0.0f;
static uint8_t recover_div = 0u;

static fp32 dm_clamp(fp32 val, fp32 min_val, fp32 max_val)
{
    if (val > max_val) return max_val;
    if (val < min_val) return min_val;
    return val;
}

static uint8_t dm_is_safe_stop(const chassis_board_rx_t *down)
{
    if (down == NULL)
        return 1u;
    if (board_down_rc_is_lost() || down->safe_stop)
        return 1u;
    if (down->s0 == RC_SW_DOWN)
        return 1u;
    return 0u;
}

/* 二连杆余弦重力补偿前馈：水平位 (q1=0) 满力臂补偿，抬升至竖直位 (q1=-PI/2) 自动平滑衰减至 0 */
static void dm_calc_gravity_tff(fp32 *tff_4340, fp32 *tff_4310)
{
    fp32 q1  = dm_motor_4340.para.pos;
    fp32 q12 = q1 + dm_motor_4310.para.pos;
    fp32 t2  = DM_4310_TFF * cosf(q12);

    *tff_4310 = t2;
    *tff_4340 = DM_4340_TFF * cosf(q1) + t2;
}

/* 检测底盘转发 0x303 的 ch4 负方向长按超过 300ms，返回 1 表示触发一次升降切换 */
static uint8_t dm_check_ch4_toggle(int16_t ch4)
{
    uint8_t triggered = 0u;

    switch (ch4_state)
    {
        case DM_CH4_IDLE:
            ch4_hold_ms = 0u;
            if (ch4 < DM_CH4_HOLD_THRES)
            {
                ch4_state = DM_CH4_HOLDING;
            }
            break;

        case DM_CH4_HOLDING:
            if (ch4 >= DM_CH4_HOLD_THRES)
            {
                ch4_state = DM_CH4_IDLE;
                ch4_hold_ms = 0u;
            }
            else
            {
                ch4_hold_ms += DM_CTRL_PERIOD_MS;
                if (ch4_hold_ms >= DM_CH4_HOLD_MS)
                {
                    triggered = 1u;
                    ch4_state = DM_CH4_WAIT_RELEASE;
                }
            }
            break;

        case DM_CH4_WAIT_RELEASE:
            if (ch4 > DM_CH4_RELEASE_THRES)
            {
                ch4_state = DM_CH4_IDLE;
                ch4_hold_ms = 0u;
            }
            break;

        default:
            ch4_state = DM_CH4_IDLE;
            ch4_hold_ms = 0u;
            break;
    }

    return triggered;
}

/* 根据底盘转发 0x303 的右摇杆上下 (ch1) 增量调整 Pitch 偏移角（独立上下限位），返回当前 Pitch 速度前馈 */
static fp32 dm_update_pitch_offset(int16_t raw)
{
    fp32 pitch_vel = 0.0f;

    if (raw > DM_PITCH_RC_DEADZONE || raw < -DM_PITCH_RC_DEADZONE)
    {
        pitch_vel = DM_PITCH_DIR * ((fp32)raw / 660.0f) * DM_PITCH_MAX_VEL;
        dm_pitch_offset = dm_clamp(dm_pitch_offset + pitch_vel * DM_CTRL_DT,
                                   DM_PITCH_UP_LIMIT_RAD, DM_PITCH_DOWN_LIMIT_RAD);
        if ((dm_pitch_offset >= DM_PITCH_DOWN_LIMIT_RAD && pitch_vel > 0.0f) ||
            (dm_pitch_offset <= DM_PITCH_UP_LIMIT_RAD && pitch_vel < 0.0f))
        {
            pitch_vel = 0.0f;
        }
    }

    return pitch_vel;
}

/* 平滑将标量斜坡过渡到 target，返回本拍变化率 */
static fp32 dm_ramp_scalar_to(volatile fp32 *val, fp32 target, fp32 vel_max)
{
    fp32 step = vel_max * DM_CTRL_DT;
    fp32 rate = 0.0f;

    if (target - *val > step)
    {
        *val += step;
        rate = vel_max;
    }
    else if (target - *val < -step)
    {
        *val -= step;
        rate = -vel_max;
    }
    else
    {
        *val = target;
        rate = 0.0f;
    }

    return rate;
}

/* 运行态双电机在线看门狗与故障/丢帧未使能自动恢复守护：
 * 返回 1 表示双电机均在线且处于正常使能态，可执行轨迹控制；
 * 返回 0 表示存在电机掉线、报故障 (>=0x08) 或使能帧丢失 (==0x00)，已自动重同步设定值并发起分频恢复。 */
static uint8_t dm_guard_active_motors(fp32 *lift_pos_set, fp32 *upper_pos_set, uint32_t *sync_timer_ms)
{
    uint8_t m4340_ok  = dm4310_is_online(&dm_motor_4340, DM_OFFLINE_TIMEOUT_MS);
    uint8_t m4310_ok  = dm4310_is_online(&dm_motor_4310, DM_OFFLINE_TIMEOUT_MS);
    uint8_t m4340_err = (dm_motor_4340.para.state >= DM_STATE_CODE_ERR_MIN) ? 1u : 0u;
    uint8_t m4310_err = (dm_motor_4310.para.state >= DM_STATE_CODE_ERR_MIN) ? 1u : 0u;
    uint8_t m4340_dis = (dm_motor_4340.para.state == DM_STATE_CODE_DISABLED) ? 1u : 0u;
    uint8_t m4310_dis = (dm_motor_4310.para.state == DM_STATE_CODE_DISABLED) ? 1u : 0u;

    if (m4340_ok && m4310_ok && !m4340_err && !m4310_err && !m4340_dis && !m4310_dis)
    {
        recover_div = 0u;
        return 1u;
    }

    /* 一旦任一关节异常，立即将轨迹设定点锚定至实测角并发起分频恢复；
     * 若原本已在 DM_STATE_UP 展开态，将 dm_pitch_offset 重锚定至当前实测相对角，既不突然低头也防长时间掉线重连猛甩 */
    *lift_pos_set   = dm_clamp(dm_motor_4340.para.pos, DM_4340_POS_MIN, DM_4340_POS_MAX);
    *upper_pos_set  = dm_clamp(dm_motor_4310.para.pos, DM_4310_POS_MIN, DM_4310_POS_MAX);
    vel_4340_filt   = dm_motor_4340.para.vel;
    imu_pitch_corr  = 0.0f;
    *sync_timer_ms  = 0u;
    if (dm_lift_state != DM_STATE_UP)
    {
        dm_pitch_offset = 0.0f;
        dm_lift_state   = DM_STATE_SYNC_UPPER;
    }
    else
    {
        dm_pitch_offset = dm_clamp(dm_motor_4310.para.pos + dm_motor_4340.para.pos - DM_4310_LEVEL_OFFSET,
                                   DM_PITCH_UP_LIMIT_RAD, DM_PITCH_DOWN_LIMIT_RAD);
    }

    fp32 tff_4340 = 0.0f, tff_4310 = 0.0f;
    dm_calc_gravity_tff(&tff_4340, &tff_4310);

    uint8_t do_cmd = (recover_div == 0u) ? 1u : 0u;
    recover_div++;
    if (recover_div >= (50u / DM_CTRL_PERIOD_MS)) /* 每 50ms 触发一次清错/重使能/在线探测，防刷爆 CAN2 邮箱 */
    {
        recover_div = 0u;
    }

    /* 分别守护下关节 4340 与上关节 4310：正常的一侧维持原位锁止，异常的一侧分频清错重使能 */
    if (!m4340_ok)
    {
        if (do_cmd) dm4310_disable(&hcan2, &dm_motor_4340);
    }
    else if (m4340_err)
    {
        if (do_cmd)
        {
            dm4310_clear_err(&hcan2, &dm_motor_4340);
            dm4310_enable(&hcan2, &dm_motor_4340);
        }
    }
    else if (m4340_dis)
    {
        if (do_cmd) dm4310_enable(&hcan2, &dm_motor_4340);
    }
    else
    {
        mit_ctrl_motor(&hcan2, &dm_motor_4340, *lift_pos_set, 0.0f, DM_4340_KP, DM_4340_KD, tff_4340);
    }

    if (!m4310_ok)
    {
        if (do_cmd) dm4310_disable(&hcan2, &dm_motor_4310);
    }
    else if (m4310_err)
    {
        if (do_cmd)
        {
            dm4310_clear_err(&hcan2, &dm_motor_4310);
            dm4310_enable(&hcan2, &dm_motor_4310);
        }
    }
    else if (m4310_dis)
    {
        if (do_cmd) dm4310_enable(&hcan2, &dm_motor_4310);
    }
    else
    {
        mit_ctrl_motor(&hcan2, &dm_motor_4310, *upper_pos_set, 0.0f, DM_4310_KP, DM_4310_KD, tff_4310);
    }

    return 0u;
}

/* 下关节斜坡升降 + 上关节同拍反相跟踪并叠加 Pitch 偏移角（含滤波速度前馈、余弦重力补偿与可选闭环积分自稳） */
static void dm_sync_move_to(fp32 lift_goal, fp32 *lift_pos_set, fp32 pitch_vel_cmd, uint8_t allow_imu_stab, uint8_t aimbot_active)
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

    fp32 imu_gyro_damp = 0.0f;
#if DM_PITCH_IMU_STAB_ENABLE
    if (allow_imu_stab && get_INS_cali_done())
    {
        /* 闭环带限幅积分外环 + 陀螺仪角速度阻尼：消除坡度稳态残差并抑制底盘加减速 Pitch 抖动 */
        const fp32 *ins_angle = get_INS_angle_point();
        const fp32 *ins_gyro  = get_gyro_data_point();
        fp32 pitch_err = dm_pitch_offset - DM_PITCH_IMU_SIGN * ins_angle[DM_PITCH_IMU_AXIS];
        fp32 err_eff = 0.0f;
        if (pitch_err > DM_PITCH_IMU_DEADZONE)
        {
            err_eff = pitch_err - DM_PITCH_IMU_DEADZONE;
        }
        else if (pitch_err < -DM_PITCH_IMU_DEADZONE)
        {
            err_eff = pitch_err + DM_PITCH_IMU_DEADZONE;
        }
        /* IMU 纠偏限位与 Pitch 手动上下限位严格同步，确保 dm_pitch_offset + imu_pitch_corr 绝不越界并防积分饱和 */
        fp32 corr_min = DM_PITCH_UP_LIMIT_RAD - dm_pitch_offset;
        fp32 corr_max = DM_PITCH_DOWN_LIMIT_RAD - dm_pitch_offset;
        if (corr_min > corr_max)
        {
            corr_min = 0.0f;
            corr_max = 0.0f;
        }
        fp32 imu_ki      = aimbot_active ? DM_PITCH_AIMBOT_IMU_KI  : DM_PITCH_IMU_KI;
        fp32 imu_gyro_kd = aimbot_active ? DM_PITCH_AIMBOT_GYRO_KD : DM_PITCH_IMU_GYRO_KD;
        imu_pitch_corr = dm_clamp(imu_pitch_corr + imu_ki * err_eff * DM_CTRL_DT,
                                  corr_min, corr_max);
        imu_gyro_damp = -imu_gyro_kd * (DM_PITCH_IMU_SIGN * ins_gyro[DM_PITCH_IMU_GYRO_AXIS]);
    }
    else
    {
        /* 退出最高处自稳时平滑斜坡归零，避免折叠启动瞬间产生位置阶跃 */
        volatile fp32 corr_tmp = imu_pitch_corr;
        (void)dm_ramp_scalar_to(&corr_tmp, 0.0f, DM_PITCH_RESET_VEL);
        imu_pitch_corr = corr_tmp;
    }
#else
    (void)allow_imu_stab;
    imu_pitch_corr = 0.0f;
#endif

    fp32 tff_4340 = 0.0f, tff_4310 = 0.0f;
    dm_calc_gravity_tff(&tff_4340, &tff_4310);

    fp32 upper_pos_cmd = dm_clamp(-dm_motor_4340.para.pos + DM_4310_LEVEL_OFFSET + dm_pitch_offset + imu_pitch_corr,
                                  DM_4310_POS_MIN, DM_4310_POS_MAX);
    fp32 upper_vel_cmd = -vel_4340_filt + pitch_vel_cmd + imu_gyro_damp;

    fp32 kp_4310 = aimbot_active ? DM_4310_AIMBOT_KP : DM_4310_KP;
    fp32 kd_4310 = aimbot_active ? DM_4310_AIMBOT_KD : DM_4310_KD;
    mit_ctrl_motor(&hcan2, &dm_motor_4340, *lift_pos_set, lift_vel_cmd,  DM_4340_KP, DM_4340_KD, tff_4340);
    mit_ctrl_motor(&hcan2, &dm_motor_4310, upper_pos_cmd, upper_vel_cmd, kp_4310,    kd_4310,    tff_4310);
}

void DM_Motor_Task(void const * argument)
{
    fp32 lift_pos_set  = 0.0f;
    fp32 upper_pos_set = 0.0f;
    uint32_t sync_timer_ms = 0u;
    uint8_t up_init_ramp = 0u;
    uint8_t up_arrived = 0u;
    uint8_t down_arrived = 0u;

    (void)argument;

    dm_motor_4310.id = 1;           // 上关节 4310: CAN_ID = 1, MST_ID = 0x11
    dm_motor_4310.ctrl.mode = 0;    // 0: MIT 模式
    dm4310_init_limit(&dm_motor_4310, DM_4310_P_MAX, DM_4310_V_MAX, DM_4310_T_MAX, DM_4310_KP_MAX, DM_4310_KD_MAX);

    dm_motor_4340.id = 2;           // 下关节 4340: CAN_ID = 2, MST_ID = 0x12
    dm_motor_4340.ctrl.mode = 0;    // 0: MIT 模式
    dm4310_init_limit(&dm_motor_4340, DM_4340_P_MAX, DM_4340_V_MAX, DM_4340_T_MAX, DM_4340_KP_MAX, DM_4340_KD_MAX);

    pm_GimbalRCPoint = get_remote_control_point();

    /* 上电立即进入失能态并探测双电机初始绝对位置（依赖 IMU 校准完成 + 双电机在线才解锁，无需死等 500ms） */
    dm4310_disable(&hcan2, &dm_motor_4310);
    dm4310_disable(&hcan2, &dm_motor_4340);
    dm_lift_state = DM_STATE_DISABLED;

    uint32_t prev_wake_tick = osKernelSysTick();

    for (;;)
    {
        chassis_board_rx_t down_snap;
        get_chassis_board_rx_snapshot(&down_snap);
        uint8_t safe_stop = dm_is_safe_stop(&down_snap);

        /* 最高优先级安全仲裁：急停或遥控断联立即直接进入失能态（无缓降延时） */
        if (safe_stop && dm_lift_state != DM_STATE_DISABLED)
        {
            dm4310_disable(&hcan2, &dm_motor_4310);
            dm4310_disable(&hcan2, &dm_motor_4340);
            dm_lift_state = DM_STATE_DISABLED;
        }

        /* 低通滤波下关节反馈角速度，消除 12-bit 速度量化噪声直接注入上关节前馈 */
        vel_4340_filt += DM_VEL_FF_LPF_ALPHA * (dm_motor_4340.para.vel - vel_4340_filt);

        switch (dm_lift_state)
        {
            case DM_STATE_DAMPING_STOP:
                /* 已取消急停缓降，直接回退至失能态 */
                dm4310_disable(&hcan2, &dm_motor_4310);
                dm4310_disable(&hcan2, &dm_motor_4340);
                dm_lift_state = DM_STATE_DISABLED;
                break;

            case DM_STATE_DISABLED:
            {
                ch4_state = DM_CH4_IDLE;
                ch4_hold_ms = 0u;
                dm_pitch_offset = 0.0f;
                imu_pitch_corr = 0.0f;
                recover_div = 0u;
                up_arrived = 0u;
                down_arrived = 0u;

                uint8_t both_online = (dm4310_is_online(&dm_motor_4340, DM_OFFLINE_TIMEOUT_MS)
                                       && dm4310_is_online(&dm_motor_4310, DM_OFFLINE_TIMEOUT_MS));

                /* 必须同时满足：1.非急停 2.云台 IMU 静止零偏校准已完成 3.双电机均已上电在线回传真实角度 */
                if (safe_stop || !get_INS_cali_done() || !both_online)
                {
                    dm4310_disable(&hcan2, &dm_motor_4310);
                    dm4310_disable(&hcan2, &dm_motor_4340);
                    lift_pos_set  = dm_motor_4340.para.pos;
                    upper_pos_set = dm_motor_4310.para.pos;
                    vel_4340_filt = dm_motor_4340.para.vel;
                    sync_timer_ms = 0u;
                }
                else
                {
                    if (dm_motor_4310.para.state >= DM_STATE_CODE_ERR_MIN)
                    {
                        dm4310_clear_err(&hcan2, &dm_motor_4310);
                    }
                    if (dm_motor_4340.para.state >= DM_STATE_CODE_ERR_MIN)
                    {
                        dm4310_clear_err(&hcan2, &dm_motor_4340);
                    }

                    lift_pos_set  = dm_clamp(dm_motor_4340.para.pos, DM_4340_POS_MIN, DM_4340_POS_MAX);
                    upper_pos_set = dm_clamp(dm_motor_4310.para.pos, DM_4310_POS_MIN, DM_4310_POS_MAX);
                    vel_4340_filt = dm_motor_4340.para.vel;
                    sync_timer_ms = 0u;

                    dm4310_enable(&hcan2, &dm_motor_4310);
                    dm4310_enable(&hcan2, &dm_motor_4340);
                    dm_lift_state = DM_STATE_SYNC_UPPER;
                }
                break;
            }

            case DM_STATE_SYNC_UPPER:
            {
                if (!dm_guard_active_motors(&lift_pos_set, &upper_pos_set, &sync_timer_ms))
                {
                    break;
                }

                /* 阶段 1：下关节 4340 保持不动，先把上关节 4310 缓慢同步到 -pos_4340 + 水平零点偏置 */
                fp32 upper_target = dm_clamp(-dm_motor_4340.para.pos + DM_4310_LEVEL_OFFSET, DM_4310_POS_MIN, DM_4310_POS_MAX);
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

                fp32 tff_4340 = 0.0f, tff_4310 = 0.0f;
                dm_calc_gravity_tff(&tff_4340, &tff_4310);

                mit_ctrl_motor(&hcan2, &dm_motor_4340, lift_pos_set,  0.0f,          DM_4340_KP, DM_4340_KD, tff_4340);
                mit_ctrl_motor(&hcan2, &dm_motor_4310, upper_pos_set, upper_vel_cmd, DM_4310_KP, DM_4310_KD, tff_4310);

                if (sync_timer_ms < DM_SYNC_TIMEOUT_MS)
                {
                    sync_timer_ms += DM_CTRL_PERIOD_MS;
                }

                fp32 align_err = fabsf(upper_target - dm_motor_4310.para.pos);
                if (fabsf(upper_target - upper_pos_set) < 0.01f
                    && (align_err < DM_SYNC_ALIGN_ERR
                        || (sync_timer_ms >= DM_SYNC_TIMEOUT_MS && align_err < DM_SYNC_MAX_ALLOW_ERR)))
                {
                    /* 对齐完成，默认进入抬升位置（云台在上） */
                    lift_pos_set = dm_clamp(dm_motor_4340.para.pos, DM_4340_POS_MIN, DM_4340_POS_MAX);
                    up_init_ramp = 1u;
                    up_arrived = 0u;
                    dm_lift_state = DM_STATE_UP;
                }
                break;
            }

            case DM_STATE_DOWN:
            {
                if (!dm_guard_active_motors(&lift_pos_set, &upper_pos_set, &sync_timer_ms))
                {
                    break;
                }

                /* 折叠/下降过程：先低头再折叠、接近底部 (-0.35 rad) 时提前同步回正、到底后锁存不再反复低头顶限位 */
                fp32 pitch_vel = 0.0f;
                if (!down_arrived
                    && dm_motor_4340.para.pos >= DM_DOWN_ARRIVE_POS
                    && fabsf(lift_pos_set - DM_LIFT_POS_DOWN) <= DM_POS_SET_ARRIVE_ERR)
                {
                    down_arrived = 1u;
                }

                if (down_arrived)
                {
                    pitch_vel = dm_ramp_scalar_to(&dm_pitch_offset, DM_PITCH_DEFAULT_DOWN, DM_PITCH_RESET_VEL);
                    dm_sync_move_to(DM_LIFT_POS_DOWN, &lift_pos_set, pitch_vel, 0u, 0u);
                }
                else if (dm_pitch_offset < 0.0f && lift_pos_set < DM_DOWN_LEVEL_EARLY_POS)
                {
                    pitch_vel = dm_ramp_scalar_to(&dm_pitch_offset, DM_FOLD_PITCH_DOWN_RAD, DM_PITCH_RESET_VEL);
                    dm_sync_move_to(lift_pos_set, &lift_pos_set, pitch_vel, 0u, 0u);
                }
                else if (lift_pos_set < DM_DOWN_LEVEL_EARLY_POS)
                {
                    pitch_vel = dm_ramp_scalar_to(&dm_pitch_offset, DM_FOLD_PITCH_DOWN_RAD, DM_PITCH_RESET_VEL);
                    dm_sync_move_to(DM_LIFT_POS_DOWN, &lift_pos_set, pitch_vel, 0u, 0u);
                }
                else
                {
                    /* 4340 从 DM_DOWN_LEVEL_EARLY_POS (-0.90) 降到 0 的后半程（约 0.6s），
                     * 4310 按 4340 进度线性缓慢回正，两轴严格同步、平滑同时到达水平 */
                    fp32 span = DM_LIFT_POS_DOWN - DM_DOWN_LEVEL_EARLY_POS;
                    fp32 progress = (span > 1e-3f) ? dm_clamp((lift_pos_set - DM_DOWN_LEVEL_EARLY_POS) / span, 0.0f, 1.0f) : 1.0f;
                    fp32 target_pitch = DM_FOLD_PITCH_DOWN_RAD + progress * (DM_PITCH_DEFAULT_DOWN - DM_FOLD_PITCH_DOWN_RAD);
                    fp32 prev_pitch = dm_pitch_offset;
                    (void)dm_ramp_scalar_to(&dm_pitch_offset, target_pitch, DM_PITCH_RESET_VEL);
                    pitch_vel = (dm_pitch_offset - prev_pitch) / DM_CTRL_DT;
                    dm_sync_move_to(DM_LIFT_POS_DOWN, &lift_pos_set, pitch_vel, 0u, 0u);
                }

                if (dm_check_ch4_toggle(down_snap.ch4))
                {
                    down_arrived = 0u;
                    up_init_ramp = 1u;
                    up_arrived = 0u;
                    dm_lift_state = DM_STATE_UP;
                }
                break;
            }

            case DM_STATE_UP:
            {
                if (!dm_guard_active_motors(&lift_pos_set, &upper_pos_set, &sync_timer_ms))
                {
                    break;
                }

                /* 抬升位置：到达最高处后锁存 up_arrived，防止 4310 抬头反作用力使 4340 轻微弹性让位 (>0.08rad) 误触发低头重置 */
                fp32 pitch_vel = 0.0f;
                fp32 up_goal_clamped = dm_clamp(DM_LIFT_POS_UP, DM_4340_POS_MIN, DM_4340_POS_MAX);
                fp32 default_up = dm_clamp(DM_PITCH_DEFAULT_UP, DM_PITCH_UP_LIMIT_RAD, DM_PITCH_DOWN_LIMIT_RAD);
                fp32 up_err = fabsf(dm_motor_4340.para.pos - up_goal_clamped);
                if (!up_arrived)
                {
                    if (up_err <= DM_UP_ARRIVE_ERR
                        && fabsf(lift_pos_set - up_goal_clamped) < DM_POS_SET_ARRIVE_ERR)
                    {
                        up_arrived = 1u;
                    }
                }
                else if (up_err > 0.35f)
                {
                    /* 仅在 4340 异常大幅坠落 (>20°) 时才解除锁存 */
                    up_arrived = 0u;
                }
                uint8_t at_top = up_arrived;
                uint8_t aimbot_pitch_on = 0u;
                if (at_top)
                {
                    vision_cmd_t vc_snap;
                    get_vision_cmd_snapshot(&vc_snap);
                    aimbot_pitch_on = (down_snap.s0 == RC_SW_UP
                                       && !vision_is_lost()
                                       && vc_snap.control != 0u) ? 1u : 0u;
                    if (aimbot_pitch_on)
                    {
                        /* 视觉 Pitch 一阶低通平滑跟踪，且不注入开关式速度前馈，彻底消除 ±3N·m 方波力矩抖动 */
                        up_init_ramp = 0u;
                        fp32 target_pitch = dm_clamp(DM_VISION_PITCH_SIGN * vc_snap.pitch,
                                                     DM_PITCH_UP_LIMIT_RAD, DM_PITCH_DOWN_LIMIT_RAD);
                        fp32 lpf_alpha = DM_CTRL_DT / (DM_VISION_PITCH_LPF_TAU + DM_CTRL_DT);
                        dm_pitch_offset += lpf_alpha * (target_pitch - dm_pitch_offset);
                        pitch_vel = 0.0f;
                    }
                    else if (down_snap.ch1 > DM_PITCH_RC_DEADZONE || down_snap.ch1 < -DM_PITCH_RC_DEADZONE)
                    {
                        up_init_ramp = 0u;
                        pitch_vel = dm_update_pitch_offset(down_snap.ch1);
                    }
                    else if (up_init_ramp)
                    {
                        pitch_vel = dm_ramp_scalar_to(&dm_pitch_offset, default_up, DM_PITCH_MAX_VEL);
                        if (fabsf(dm_pitch_offset - default_up) < 0.005f)
                        {
                            up_init_ramp = 0u;
                        }
                    }
                }
                else
                {
                    pitch_vel = dm_ramp_scalar_to(&dm_pitch_offset, default_up, DM_PITCH_MAX_VEL);
                }

                dm_sync_move_to(DM_LIFT_POS_UP, &lift_pos_set, pitch_vel, at_top, aimbot_pitch_on);
                if (dm_check_ch4_toggle(down_snap.ch4))
                {
                    down_arrived = 0u;
                    dm_lift_state = DM_STATE_DOWN;
                }
                break;
            }

            default:
                dm_lift_state = DM_STATE_DISABLED;
                break;
        }

        theta = rad_format(dm_motor_4310.para.pos + dm_motor_4340.para.pos);
        osDelayUntil(&prev_wake_tick, DM_CTRL_PERIOD_MS);
    }
}

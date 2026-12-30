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
#include <math.h>

gimbal_para_t gimbal_para;
static volatile uint8_t s_gimbal_active = 0u;

static void gimbal_init(gimbal_para_t *gimbal_init_point);
fp32 gimbal_rc_to_omega(int16_t rc_raw, fp32 *last_omega);
static void gimbal_feed_back(gimbal_para_t *gimbal_feed_back_point, const gimbal_board_rx_t *up);
static void gimbal_set_control(gimbal_para_t *gimbal_set_control_point, const RC_ctrl_t *rc);
static void gimbal_control_loop(gimbal_para_t *gimbal_control_loop_point, const gimbal_board_rx_t *up);
static void gimbal_disable(gimbal_para_t *gimbal_disable_point);

fp32 tx[10];

void Gimbal_Task(void const * argument)
{
    (void)argument;
    gimbal_board_rx_t up_snap;
    uint8_t down_tx_div = 0u;
    uint8_t down_tx_seq = 0u;

    gimbal_init(&gimbal_para);
    uint32_t prev_wake_tick = osKernelSysTick();

    for(;;)
    {
        /* 0. 读取底盘本板 USART3 (DBUS) 遥控数据，并以 200Hz (每5ms) 通过 CAN2 0x303 转发给云台 C 板 */
        const RC_ctrl_t *rc = get_remote_control_point();
        uint8_t local_safe_stop = (rc == NULL
                                   || rc_is_lost()
                                   || RC_data_is_error()
                                   || rc->rc.s[GLOBAL_STOP_CHANNEL] == RC_SW_DOWN) ? 1u : 0u;

        if (down_tx_div == 0u)
        {
            uint8_t down_flags = 0u;
            if (local_safe_stop)
                down_flags |= DOWN_FLAG_SAFE_STOP_BIT;
            if (rc != NULL)
            {
                down_flags |= (uint8_t)(((uint8_t)rc->rc.s[0] & 0x03u) << DOWN_FLAG_S0_SHIFT);
                down_flags |= (uint8_t)(((uint8_t)rc->rc.s[1] & 0x03u) << DOWN_FLAG_S1_SHIFT);
            }
            int16_t ch1 = (rc != NULL && !local_safe_stop) ? rc->rc.ch[GIMBAL_PITCH_CHANNEL] : 0;
            int16_t ch4 = (rc != NULL && !local_safe_stop) ? rc->rc.ch[SHOOT_CONTROL_CHANNEL] : 0;
            CAN_send_chassis_rc_state(ch1, ch4, down_flags, down_tx_seq++);
        }
        down_tx_div++;
        if (down_tx_div >= 5u)
        {
            down_tx_div = 0u;
        }

        /* 1. 原子拷贝云台状态/惯导快照，防止 -O3 寄存器缓存与 CAN2 中断跨字段撕裂 */
        get_gimbal_board_rx_snapshot(&up_snap);
        gimbal_feed_back(&gimbal_para, &up_snap);

        /* 2. 六重安全兜底：底盘本地急停/失联 / 云台0x302超时 / 云台0x301 IMU超时 / 云台或底盘IMU未完成静止校准 */
        if (get_chassis_mode() == CHASSIS_NO_MOVE
            || local_safe_stop
            || board_rc_is_lost()
            || board_imu_is_lost()
            || !up_snap.imu_ready
            || !get_INS_cali_done())
        {
            s_gimbal_active = 0u;
            gimbal_disable(&gimbal_para);
            CAN_cmd_gimbal(0, 0);
        }
        else
        {
            s_gimbal_active = 1u;
            gimbal_set_control(&gimbal_para, rc);
            gimbal_control_loop(&gimbal_para, &up_snap);

            CAN_cmd_gimbal(gimbal_para.gimbal_motor[GIMBAL_YAW_MOTOR].give_current,
                           gimbal_para.gimbal_motor[1].give_current);
        }

        /* 3. VOFA+ 10通道同拍遥测（置于控制环之后，保证目标与反馈严格同拍对齐，无 1ms 相位错位）：
         * tx[0..2]: Yaw 6020  (世界系目标转速rpm, 云台IMU世界系实际转速rpm, 位置环输出 pos_out)
         * tx[3..5]: 拨弹 3508 (目标转速, 实际转速, 输出电流)
         * tx[6..9]: 双板状态  (云台Yaw deg, 相对角yaw_rel deg, 底盘gyro_z rpm, 状态码 imu*10+fric) */
        tx[0] = gimbal_para.gimbal_motor[GIMBAL_YAW_MOTOR].speed_set;
        tx[1] = gimbal_para.yaw_world_gyro_rads * RADS_TO_RPM;
        tx[2] = gimbal_para.yaw_pos_out;
        tx[3] = f_TriggerTargetRPM;
        tx[4] = (fp32)get_trigger_motor_measure_point()->speed_rpm;
        tx[5] = (fp32)s_TriggerGiveCurrent;
        tx[6] = gimbal_para.yaw_angle_ins * (180.0f / PI);
        tx[7] = gimbal_para.yaw_relatively_angle * (180.0f / PI);
        tx[8] = (CHASSIS_IMU_YAW_SIGN * gimbal_para.gimbal_ins_gyro_point[2]) * RADS_TO_RPM;
        tx[9] = (fp32)(gimbal_para.aimbot_active * 100u + up_snap.imu_ready * 10u + up_snap.fric_ready);

        vofa_transmit(tx);

        /* 4. 严格 1kHz 绝对周期延时，保障 35Hz 陷波器与 18Hz 低通频点零漂移 */
        osDelayUntil(&prev_wake_tick, 1u);
    }
}


static void gimbal_init(gimbal_para_t *gimbal_init_point)
{
    /* 位置环速率阻尼改由云台连续角速度直接提供，避免离散误差差分噪声与目标阶跃冲击，故 PID_init 的 Kd 槽填 0 */
    const fp32 gimbal_yaw_speed_pid[3] = {GIMBAL_YAW_SPEED_KP, GIMBAL_YAW_SPEED_KI, GIMBAL_YAW_SPEED_KD};
    const fp32 gimbal_yaw_position_pid[3] = {GIMBAL_YAW_POSITION_KP, 0.0f, 0.0f};
    gimbal_board_rx_t init_snap;

    gimbal_init_point->gimbal_remote_point = get_remote_control_point();
    gimbal_init_point->gimbal_ins_angle_point = get_INS_angle_point();
    gimbal_init_point->gimbal_ins_gyro_point = get_gyro_data_point();

    gimbal_init_point->gimbal_motor[GIMBAL_YAW_MOTOR].gimbal_motor_point =
        get_gimbal_motor_measure_point(GIMBAL_YAW_MOTOR);

    PID_init(&gimbal_init_point->gimbal_motor[GIMBAL_YAW_MOTOR].speed_pid, PID_POSITION, gimbal_yaw_speed_pid,
             GIMBAL_YAW_SPEED_MAX_OUT, GIMBAL_YAW_SPEED_MAX_IOUT);

    PID_init(&gimbal_init_point->gimbal_yaw_position_pid, PID_POSITION, gimbal_yaw_position_pid,
             GIMBAL_YAW_POSITION_MAX_OUT, GIMBAL_YAW_POSITION_MAX_IOUT);

    get_gimbal_board_rx_snapshot(&init_snap);
    gimbal_feed_back(gimbal_init_point, &init_snap);
    gimbal_disable(gimbal_init_point);
}


/**
 * @brief  摇杆原始值 -> 无缝死区 -> 立方曲线 -> 一阶低通滤波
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

static void gimbal_feed_back(gimbal_para_t *gimbal_feed_back_point, const gimbal_board_rx_t *up)
{
    // 1. 云台相对底盘角度 (rad, [-PI, PI]，严格统一为世界系逆时针为正)，供底盘无头模式与底盘跟随使用
    uint16_t now_ecd = gimbal_feed_back_point->gimbal_motor[0].gimbal_motor_point->ecd;
    fp32 yaw_rel = rad_format(YAW_ECD_DIR_SIGN * (fp32)((int32_t)now_ecd - YAW_FRONT_ECD) * ECD_TO_RAD);
    gimbal_feed_back_point->yaw_relatively_angle = yaw_rel;

    // 2. 云台 C 板惯导世界系绝对航向角与已做四元数倾斜投影的世界系 Z 轴角速度
    gimbal_feed_back_point->yaw_angle_ins = rad_format(GIMBAL_IMU_YAW_SIGN * up->gimbal_yaw);
    gimbal_feed_back_point->yaw_world_gyro_rads = GIMBAL_IMU_YAW_SIGN * up->gimbal_gyro_z;
    gimbal_feed_back_point->gimbal_motor[0].speed_rpm = gimbal_feed_back_point->gimbal_motor[0].gimbal_motor_point->speed_rpm;
}

static void gimbal_set_control(gimbal_para_t *gimbal_set_control_point, const RC_ctrl_t *rc)
{
    chassis_mode_e mode = get_chassis_mode();

    if ((mode == CHASSIS_HEADLESS || mode == CHASSIS_NORMAL || mode == CHASSIS_RECENTER) && rc != NULL)
    {
        /* 仅当从断电态 (CHASSIS_NO_MOVE) 重新上电切入工作模式时才重锁当前角；
         * 在无头 / 小陀螺 / 跟随工作模式之间切换时保持原世界系目标角无缝锁定 */
        if (gimbal_set_control_point->last_mode == CHASSIS_NO_MOVE)
        {
            gimbal_set_control_point->yaw_angle_set = gimbal_set_control_point->yaw_angle_ins;
            gimbal_set_control_point->yaw_omega_filt = 0.0f;
            gimbal_set_control_point->aimbot_active = 0u;
        }

        vision_cmd_t vc_snap;
        get_vision_cmd_snapshot(&vc_snap);
        uint8_t want_aimbot = (rc->rc.s[GLOBAL_STOP_CHANNEL] == RC_SW_UP
                               && !vision_is_lost()
                               && vc_snap.control != 0u) ? 1u : 0u;

        if (want_aimbot)
        {
            /* 视觉自瞄接管：跟踪上位机世界系绝对目标 Yaw 角，并按新帧到达间隔估算目标角速度前馈 */
            fp32 target_yaw = rad_format(VISION_YAW_SIGN * vc_snap.yaw);
            if (!gimbal_set_control_point->aimbot_active)
            {
                gimbal_set_control_point->last_vision_yaw   = target_yaw;
                gimbal_set_control_point->last_vision_rx_ms = vc_snap.last_rx_ms;
                gimbal_set_control_point->vision_yaw_vel_ff = 0.0f;
            }
            else if (vc_snap.last_rx_ms != gimbal_set_control_point->last_vision_rx_ms)
            {
                uint32_t dt_ms = vc_snap.last_rx_ms - gimbal_set_control_point->last_vision_rx_ms;
                if (dt_ms >= 2u && dt_ms <= 100u)
                {
                    fp32 delta_yaw = rad_format(target_yaw - gimbal_set_control_point->last_vision_yaw);
                    /* 小陀螺切装甲板时的单帧大跳变 (>2°) 不参与速度微分，防止把速度前馈反向打毒 */
                    if (fabsf(delta_yaw) <= GIMBAL_YAW_AIMBOT_JUMP_THRES)
                    {
                        fp32 raw_vel = delta_yaw / ((fp32)dt_ms * 0.001f);
                        if (raw_vel >  6.0f) raw_vel =  6.0f;
                        if (raw_vel < -6.0f) raw_vel = -6.0f;
                        gimbal_set_control_point->vision_yaw_vel_ff +=
                            GIMBAL_YAW_AIMBOT_VEL_LPF_ALPHA * (raw_vel - gimbal_set_control_point->vision_yaw_vel_ff);
                    }
                }
                else
                {
                    gimbal_set_control_point->vision_yaw_vel_ff = 0.0f;
                }
                gimbal_set_control_point->last_vision_yaw   = target_yaw;
                gimbal_set_control_point->last_vision_rx_ms = vc_snap.last_rx_ms;
            }
            else if ((HAL_GetTick() - gimbal_set_control_point->last_vision_rx_ms) > 35u)
            {
                gimbal_set_control_point->vision_yaw_vel_ff *= 0.92f;
            }

            gimbal_set_control_point->yaw_angle_set  = target_yaw;
            gimbal_set_control_point->yaw_omega_cmd  = 0.0f;
            gimbal_set_control_point->yaw_omega_filt = 0.0f;
            gimbal_set_control_point->aimbot_active  = 1u;
        }
        else
        {
            /* 退出自瞄或丢目标的瞬间：将目标角重锁为当前实测角，防止云台回弹甩回自瞄前的旧角度 */
            if (gimbal_set_control_point->aimbot_active)
            {
                gimbal_set_control_point->yaw_angle_set     = gimbal_set_control_point->yaw_angle_ins;
                gimbal_set_control_point->yaw_omega_filt    = 0.0f;
                gimbal_set_control_point->vision_yaw_vel_ff = 0.0f;
                gimbal_set_control_point->aimbot_active     = 0u;
            }

            fp32 omega_cmd = gimbal_rc_to_omega(-rc->rc.ch[GIMBAL_YAW_CHANNEL], &gimbal_set_control_point->yaw_omega_filt);
            gimbal_set_control_point->yaw_omega_cmd = omega_cmd;
            gimbal_set_control_point->yaw_angle_set = rad_format(gimbal_set_control_point->yaw_angle_set + omega_cmd * YAW_LPF_DT);

            if (omega_cmd != 0.0f)
            {
                fp32 lead = rad_format(gimbal_set_control_point->yaw_angle_set - gimbal_set_control_point->yaw_angle_ins);
                if (lead >  LEAD_LIMIT) gimbal_set_control_point->yaw_angle_set = rad_format(gimbal_set_control_point->yaw_angle_ins + LEAD_LIMIT);
                else if (lead < -LEAD_LIMIT) gimbal_set_control_point->yaw_angle_set = rad_format(gimbal_set_control_point->yaw_angle_ins - LEAD_LIMIT);
            }
        }
    }
    else
    {
        gimbal_set_control_point->yaw_angle_set = gimbal_set_control_point->yaw_angle_ins;
        gimbal_set_control_point->yaw_omega_filt = 0.0f;
        gimbal_set_control_point->yaw_omega_cmd  = 0.0f;
        gimbal_set_control_point->aimbot_active  = 0u;
    }

    gimbal_set_control_point->last_mode = (uint8_t)mode;
}


static void gimbal_control_loop(gimbal_para_t *g, const gimbal_board_rx_t *up)
{
    /* 1. 世界系位置误差过零归一化 + 无缝微死区 */
    fp32 err = rad_format(g->yaw_angle_set - g->yaw_angle_ins);
    if (err > GIMBAL_YAW_POS_DEADZONE)       err -= GIMBAL_YAW_POS_DEADZONE;
    else if (err < -GIMBAL_YAW_POS_DEADZONE) err += GIMBAL_YAW_POS_DEADZONE;
    else                                     err = 0.0f;

    /* 按当前是否自瞄选择对应 PID 参数（手动与自瞄完全独立，互不影响手感） */
    fp32 pos_kp    = g->aimbot_active ? GIMBAL_YAW_AIMBOT_POS_KP    : GIMBAL_YAW_POSITION_KP;
    fp32 pos_ki    = g->aimbot_active ? GIMBAL_YAW_AIMBOT_POS_KI    : GIMBAL_YAW_POSITION_KI;
    fp32 pos_kd    = g->aimbot_active ? GIMBAL_YAW_AIMBOT_POS_KD    : GIMBAL_YAW_POSITION_KD;
    fp32 fric_gain = g->aimbot_active ? GIMBAL_YAW_AIMBOT_FRIC_GAIN : GIMBAL_YAW_POS_FRIC_GAIN;
    g->gimbal_motor[0].speed_pid.Kp = g->aimbot_active ? GIMBAL_YAW_AIMBOT_SPEED_KP : GIMBAL_YAW_SPEED_KP;

    /* 2. 细调区抗饱和积分 + 推杆/大误差平滑泄放（既彻底消除 ~3° 静摩擦死区静差，又保证急转松手零超调） */
    if (g->yaw_omega_cmd != 0.0f || fabsf(err) >= GIMBAL_YAW_POS_ISEP_ERR)
    {
        g->gimbal_yaw_position_pid.Iout *= 0.90f;
        if (fabsf(g->gimbal_yaw_position_pid.Iout) < 0.01f)
        {
            g->gimbal_yaw_position_pid.Iout = 0.0f;
        }
    }
    else
    {
        /* 仅在总电流未同向饱和时累积细调积分 (Conditional Anti-Windup) */
        if (!((g->yaw_cur_filt >= (GIMBAL_YAW_SPEED_MAX_OUT - 100.0f) && err > 0.0f) ||
              (g->yaw_cur_filt <= -(GIMBAL_YAW_SPEED_MAX_OUT - 100.0f) && err < 0.0f)))
        {
            g->gimbal_yaw_position_pid.Iout += pos_ki * err;
            if (g->gimbal_yaw_position_pid.Iout > GIMBAL_YAW_POSITION_MAX_IOUT)
                g->gimbal_yaw_position_pid.Iout = GIMBAL_YAW_POSITION_MAX_IOUT;
            else if (g->gimbal_yaw_position_pid.Iout < -GIMBAL_YAW_POSITION_MAX_IOUT)
                g->gimbal_yaw_position_pid.Iout = -GIMBAL_YAW_POSITION_MAX_IOUT;
        }
    }

    /* 位置环输出 = P + 细调I - 直接陀螺仪速率阻尼（无目标阶跃冲击、无跨 ±PI 跳变毛刺） */
    fp32 pos_p_i = pos_kp * err + g->gimbal_yaw_position_pid.Iout;
    fp32 pos_d   = (g->yaw_omega_cmd == 0.0f) ? (-pos_kd * g->yaw_world_gyro_rads) : 0.0f;
    fp32 pos_out = pos_p_i + pos_d;
    if (pos_out >  GIMBAL_YAW_POSITION_MAX_OUT) pos_out =  GIMBAL_YAW_POSITION_MAX_OUT;
    if (pos_out < -GIMBAL_YAW_POSITION_MAX_OUT) pos_out = -GIMBAL_YAW_POSITION_MAX_OUT;
    g->yaw_pos_out = pos_out;

    /* 3. 世界系速度内环（手动叠加摇杆速度前馈，自瞄叠加视觉目标角速度前馈） */
    fp32 ff_rads = g->aimbot_active
                   ? (GIMBAL_YAW_AIMBOT_VEL_FF_GAIN * g->vision_yaw_vel_ff)
                   : (GIMBAL_YAW_RC_FF_GAIN * g->yaw_omega_cmd);
    fp32 rc_ff_rpm = ff_rads * RADS_TO_RPM;
    g->gimbal_motor[GIMBAL_YAW_MOTOR].speed_set = pos_out + rc_ff_rpm;

    fp32 gimbal_gyro_rpm = g->yaw_world_gyro_rads * RADS_TO_RPM;
    fp32 pid_cur = PID_calc(&g->gimbal_motor[0].speed_pid,
                            gimbal_gyro_rpm,
                            g->gimbal_motor[GIMBAL_YAW_MOTOR].speed_set);
    if (up->dm_folded)
    {
        pid_cur *= GIMBAL_YAW_FOLD_GAIN_SCALE;
    }

    /* 4. 仅对反馈回路电流做 18Hz 二阶巴特沃斯低通滤波（抑制高频反馈噪声） */
    fp32 lpf_pid_cur = GIMBAL_YAW_LPF_B0 * pid_cur
                     + GIMBAL_YAW_LPF_B1 * g->lpf_x1
                     + GIMBAL_YAW_LPF_B2 * g->lpf_x2
                     - GIMBAL_YAW_LPF_A1 * g->lpf_y1
                     - GIMBAL_YAW_LPF_A2 * g->lpf_y2;

    g->lpf_x2 = g->lpf_x1;
    g->lpf_x1 = pid_cur;
    g->lpf_y2 = g->lpf_y1;
    g->lpf_y1 = lpf_pid_cur;

    /* 5. 底盘陀螺仪无缝死区 + 开环库仑动摩擦力前馈（旁路 18Hz 低通消除 ~12ms 滞后，保留进 35Hz 陷波防拨响皮带） */
    fp32 chassis_gyro_z = CHASSIS_IMU_YAW_SIGN * g->gimbal_ins_gyro_point[2];
    g->chassis_gyro_z_filt += GIMBAL_YAW_GYRO_LPF_ALPHA * (chassis_gyro_z - g->chassis_gyro_z_filt);

    fp32 gyro_ff = 0.0f;
    if (g->chassis_gyro_z_filt > GIMBAL_YAW_GYRO_DEADZONE)
        gyro_ff = g->chassis_gyro_z_filt - GIMBAL_YAW_GYRO_DEADZONE;
    else if (g->chassis_gyro_z_filt < -GIMBAL_YAW_GYRO_DEADZONE)
        gyro_ff = g->chassis_gyro_z_filt + GIMBAL_YAW_GYRO_DEADZONE;

    fp32 rel_ff_rpm = (ff_rads - GIMBAL_YAW_GYRO_FF_GAIN * gyro_ff) * RADS_TO_RPM
                    + fric_gain * pos_p_i;

    fp32 fric_ff = 0.0f;
    if (rel_ff_rpm > GIMBAL_YAW_FRIC_FF_RAMP_RPM)        fric_ff =  GIMBAL_YAW_FRIC_FF_CUR;
    else if (rel_ff_rpm < -GIMBAL_YAW_FRIC_FF_RAMP_RPM)  fric_ff = -GIMBAL_YAW_FRIC_FF_CUR;
    else                                                 fric_ff = (GIMBAL_YAW_FRIC_FF_CUR / GIMBAL_YAW_FRIC_FF_RAMP_RPM) * rel_ff_rpm;

    /* 6. 合并低通后反馈电流与零滞后摩擦前馈，统一过 35Hz 二阶陷波器滤除同步带机械谐振频段 */
    fp32 pre_notch_cur = lpf_pid_cur + fric_ff;
    fp32 notch_cur = GIMBAL_YAW_NOTCH_B0 * pre_notch_cur
                   + GIMBAL_YAW_NOTCH_B1 * g->notch_x1
                   + GIMBAL_YAW_NOTCH_B2 * g->notch_x2
                   - GIMBAL_YAW_NOTCH_A1 * g->notch_y1
                   - GIMBAL_YAW_NOTCH_A2 * g->notch_y2;

    g->notch_x2 = g->notch_x1;
    g->notch_x1 = pre_notch_cur;
    g->notch_y2 = g->notch_y1;
    g->notch_y1 = notch_cur;

    if (notch_cur >  GIMBAL_YAW_SPEED_MAX_OUT) notch_cur =  GIMBAL_YAW_SPEED_MAX_OUT;
    if (notch_cur < -GIMBAL_YAW_SPEED_MAX_OUT) notch_cur = -GIMBAL_YAW_SPEED_MAX_OUT;
    g->yaw_cur_filt = notch_cur;

    /* 7. 最后一步映射至 GM6020 电机物理安装方向 */
    g->gimbal_motor[0].give_current = (int16_t)(YAW_ECD_DIR_SIGN * g->yaw_cur_filt);
}

static void gimbal_disable(gimbal_para_t *gimbal_disable_point)
{
    for(int i = 0; i < 2; i++)
    {
        PID_clear(&gimbal_disable_point->gimbal_motor[i].speed_pid);
        gimbal_disable_point->gimbal_motor[i].speed_set = 0.0f;
        gimbal_disable_point->gimbal_motor[i].give_current = 0;
    }
    PID_clear(&gimbal_disable_point->gimbal_yaw_position_pid);
    PID_clear(&gimbal_disable_point->gimbal_pitch_position_pid);

    gimbal_disable_point->yaw_pos_out = 0.0f;
    gimbal_disable_point->yaw_omega_filt = 0.0f;
    gimbal_disable_point->yaw_omega_cmd  = 0.0f;
    gimbal_disable_point->yaw_angle_set = gimbal_disable_point->yaw_angle_ins;
    gimbal_disable_point->last_mode = CHASSIS_NO_MOVE;
    gimbal_disable_point->aimbot_active = 0u;
    gimbal_disable_point->last_vision_rx_ms = 0u;
    gimbal_disable_point->last_vision_yaw = 0.0f;
    gimbal_disable_point->vision_yaw_vel_ff = 0.0f;
    gimbal_disable_point->yaw_rpm_filt = 0.0f;
    gimbal_disable_point->chassis_gyro_z_filt = 0.0f;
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

uint8_t gimbal_is_active(void)
{
    return s_gimbal_active;
}

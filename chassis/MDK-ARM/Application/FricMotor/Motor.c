#include "Motor.h"
#include "INS_task.h"
#include "FreeRTOS.h"
#include "task.h"
#include "cmsis_os.h"
#include "math.h"
#include "Gimbal_Task.h"

pid_type_def shoot_pid[4];
fp32 shoot_pid_param[3] = {SHOOT_MOTOR_PID_KP, SHOOT_MOTOR_PID_KI, SHOOT_MOTOR_PID_KD};
static const fp32 chassis_follow_pid_param[3] = {CHASSIS_FOLLOW_PID_KP, CHASSIS_FOLLOW_PID_KI, CHASSIS_FOLLOW_PID_KD};

const RC_ctrl_t *pm_ChassisRCPoint;

volatile uint16_t ui_SetShootRPM = 0;
volatile uint16_t ui_ShootRPM = InitialShootRPM;

chassis_para_t chassis_para;

static void f_ChassisInit(chassis_para_t *chassis_set_control_point);
static void f_CMDShootMotorCurrent(chassis_para_t *chassis_set_mode_point);
static void chassis_set_mode(chassis_para_t *chassis_set_mode_point, const RC_ctrl_t *rc);
static void chassis_set_speed(chassis_para_t *chassis_set_control_point, const RC_ctrl_t *rc);
static void chassis_calculate_wheelspeed(chassis_para_t *chassis_set_control_point);

static fp32 ramp_step_to(fp32 current, fp32 target, fp32 step)
{
    if (target - current > step)
        return current + step;
    if (target - current < -step)
        return current - step;
    return target;
}

void Motor_Task(void const * argument)
{
    (void)argument;

    f_ChassisInit(&chassis_para);
    uint32_t prev_wake_tick = osKernelSysTick();

    for(;;)
    {
        pm_ChassisRCPoint = get_remote_control_point();

        chassis_set_mode(&chassis_para, pm_ChassisRCPoint);
        chassis_set_speed(&chassis_para, pm_ChassisRCPoint);
        chassis_calculate_wheelspeed(&chassis_para);
        f_CMDShootMotorCurrent(&chassis_para);

        osDelayUntil(&prev_wake_tick, 1u);
    }
}

static void f_ChassisInit(chassis_para_t *chassis_set_control_point)
{
    osDelay(200);

    pm_ChassisRCPoint = get_remote_control_point();

    for (uint8_t i = 0; i < 4u; i++)
    {
        chassis_set_control_point->chassis_motor[i].motor_point = get_chassis_motor_measure_point(i);
        chassis_set_control_point->chassis_motor[i].speed_rpm = chassis_set_control_point->chassis_motor[i].motor_point->speed_rpm;
        PID_init(&chassis_set_control_point->chassis_motor[i].speed_pid, PID_POSITION, shoot_pid_param, SHOOT_MOTOR_MAX_OUT, SHOOT_MOTOR_MAX_IOUT);
    }
    PID_init(&chassis_set_control_point->follow_pid, PID_POSITION, chassis_follow_pid_param, CHASSIS_FOLLOW_MAX_OUT, CHASSIS_FOLLOW_MAX_IOUT);

    chassis_set_control_point->chassis_remote_point = pm_ChassisRCPoint;
    chassis_set_control_point->chassis_mode = CHASSIS_NO_MOVE;
}

/* 无头模式二维正交旋转矩阵：把云台系平移摇杆向量直接投影到车体系 (替代原 atan2+sqrt 及错误的 2*PI-beta 分支) */
static void chassis_headless_set_control(const int16_t *rc_ch, chassis_twist_t *speed_cmd_point,
                                         fp32 yaw_rel_rad)
{
    fp32 fx = (fp32)rc_ch[CHASSIS_X_CHANNEL];
    fp32 fy = (fp32)rc_ch[CHASSIS_W_CHANNEL];
    fp32 c  = cosf(yaw_rel_rad);
    fp32 s  = sinf(yaw_rel_rad);

    speed_cmd_point->vx = fx * c + fy * s;
    speed_cmd_point->vy = fx * s - fy * c;
}

/* 正交拨杆操作逻辑（DR16 接收机直连底盘 C 板 USART3）：
 * - 右拨杆 s[0]：下=全局下电急停，中=手动模式(关自瞄)，上=开启自瞄许可
 * - 左拨杆 s[1]：上=无头+小陀螺，中=无头(关小陀螺)，下=底盘跟随(关小陀螺) */
static void chassis_set_mode(chassis_para_t *chassis_set_mode_point, const RC_ctrl_t *rc)
{
    /* 最高优先级安全仲裁：底盘本地遥控失联、数据异常、右拨杆急停 或 IMU 零漂校准未完成 -> 强制断电锁定 */
    if (rc == NULL
        || rc_is_lost()
        || RC_data_is_error()
        || rc->rc.s[GLOBAL_STOP_CHANNEL] == RC_SW_DOWN
        || !get_INS_cali_done())
    {
        chassis_set_mode_point->chassis_mode = CHASSIS_NO_MOVE;
        chassis_set_mode_point->chassis_spin = SPIN_OFF;
        return;
    }

    if (rc->rc.s[CHASSIS_MODE_CHANNEL] == RC_SW_UP)
    {
        chassis_set_mode_point->chassis_mode = CHASSIS_HEADLESS;
        chassis_set_mode_point->chassis_spin = SPIN_ON;
    }
    else if (rc->rc.s[CHASSIS_MODE_CHANNEL] == RC_SW_MID)
    {
        chassis_set_mode_point->chassis_mode = CHASSIS_HEADLESS;
        chassis_set_mode_point->chassis_spin = SPIN_OFF;
    }
    else if (rc->rc.s[CHASSIS_MODE_CHANNEL] == RC_SW_DOWN)
    {
        chassis_set_mode_point->chassis_mode = CHASSIS_RECENTER;
        chassis_set_mode_point->chassis_spin = SPIN_OFF;
    }
    else
    {
        chassis_set_mode_point->chassis_mode = CHASSIS_NO_MOVE;
        chassis_set_mode_point->chassis_spin = SPIN_OFF;
    }
}

static void chassis_set_speed(chassis_para_t *c, const RC_ctrl_t *rc)
{
    const fp32 yaw_rel_raw = *get_gimbal_yaw_relative_angle_point();
    const uint8_t yaw_6020_online = motor_is_online(get_gimbal_motor_measure_point(GIMBAL_YAW_MOTOR), MOTOR_OFFLINE_TIMEOUT_MS);

    int16_t raw_ch0 = (rc != NULL) ? rc->rc.ch[0] : 0;
    int16_t raw_ch2 = (rc != NULL) ? rc->rc.ch[2] : 0;
    int16_t raw_ch3 = (rc != NULL) ? rc->rc.ch[3] : 0;

    /* 摇杆死区兜底，防止轻微零漂造成蠕动 */
    int16_t ch2 = (raw_ch2 > -RC_MIN_LIMIT && raw_ch2 < RC_MIN_LIMIT) ? 0 : raw_ch2;
    int16_t ch3 = (raw_ch3 > -RC_MIN_LIMIT && raw_ch3 < RC_MIN_LIMIT) ? 0 : raw_ch3;

    c->rc_ch[0] = raw_ch0;
    c->rc_ch[1] = 0;
    c->rc_ch[2] = ch2;
    c->rc_ch[3] = ch3;

    switch (c->chassis_mode)
    {
        case CHASSIS_NO_MOVE:
            PID_clear(&c->follow_pid);
            c->chassis_speed_cmd.vx = 0.0f;
            c->chassis_speed_cmd.vy = 0.0f;
            c->chassis_speed_cmd.wz = 0.0f;
            c->chassis_speed_set.vx = 0.0f;
            c->chassis_speed_set.vy = 0.0f;
            c->chassis_speed_set.wz = 0.0f;
            return;

        case CHASSIS_HEADLESS:
            PID_clear(&c->follow_pid);
            c->spin = (c->chassis_spin == SPIN_ON) ? CHASSIS_SPIN_WZ : 0;
            /* 若 6020 编码器离线，自动退化为车体系平移并停小陀螺，防止按错误角度乱跑 */
            if (yaw_6020_online)
            {
                chassis_headless_set_control(c->rc_ch, &c->chassis_speed_cmd, yaw_rel_raw);
                c->chassis_speed_cmd.wz = (fp32)c->spin;
            }
            else
            {
                c->chassis_speed_cmd.vx = (fp32)ch3;
                c->chassis_speed_cmd.vy = -(fp32)ch2;
                c->chassis_speed_cmd.wz = 0.0f;
            }
            break;

        case CHASSIS_NORMAL:
            PID_clear(&c->follow_pid);
            c->chassis_speed_cmd.vy = 0.0f;
            c->chassis_speed_cmd.vx = (fp32)ch3;
            c->chassis_speed_cmd.wz = (fp32)ch2;
            break;

        case CHASSIS_RECENTER:
        {
            /* 6020 在线且 Yaw 闭环已使能校验：防止 6020 掉线或未使能（云台随底盘摩擦同转）时底盘跟随无限疯转像小陀螺 */
            if (!yaw_6020_online || !gimbal_is_active())
            {
                PID_clear(&c->follow_pid);
                c->chassis_speed_cmd.vx = (fp32)ch3;
                c->chassis_speed_cmd.vy = -(fp32)ch2;
                c->chassis_speed_cmd.wz = 0.0f;
                break;
            }

            fp32 yaw_rel = yaw_rel_raw;
            if (yaw_rel > CHASSIS_FOLLOW_DEADZONE)       yaw_rel -= CHASSIS_FOLLOW_DEADZONE;
            else if (yaw_rel < -CHASSIS_FOLLOW_DEADZONE) yaw_rel += CHASSIS_FOLLOW_DEADZONE;
            else                                         yaw_rel = 0.0f;

            chassis_headless_set_control(c->rc_ch, &c->chassis_speed_cmd, yaw_rel_raw);
            c->chassis_speed_cmd.wz =
                CHASSIS_FOLLOW_DIR * PID_calc_meas_d(&c->follow_pid, yaw_rel, 0.0f, CHASSIS_FOLLOW_D_LPF_ALPHA);
            break;
        }

        default:
            PID_clear(&c->follow_pid);
            c->chassis_speed_cmd.vx = 0.0f;
            c->chassis_speed_cmd.vy = 0.0f;
            c->chassis_speed_cmd.wz = 0.0f;
            break;
    }

    /* 平移与旋转加速度斜坡限制：消除急推急松打滑、抬头晃动与母线掉压 */
    c->chassis_speed_set.vx = ramp_step_to(c->chassis_speed_set.vx, c->chassis_speed_cmd.vx, CHASSIS_TRANS_RAMP_STEP);
    c->chassis_speed_set.vy = ramp_step_to(c->chassis_speed_set.vy, c->chassis_speed_cmd.vy, CHASSIS_TRANS_RAMP_STEP);
    c->chassis_speed_set.wz = ramp_step_to(c->chassis_speed_set.wz, c->chassis_speed_cmd.wz, CHASSIS_WZ_RAMP_STEP);
}

static void chassis_calculate_wheelspeed(chassis_para_t *c)
{
    fp32 vx = c->chassis_speed_set.vx;
    fp32 vy = c->chassis_speed_set.vy;
    fp32 wz_term = CHASSIS_WZ_R * c->chassis_speed_set.wz;

    fp32 wheel_rpm[4];
    wheel_rpm[0] = CHASSIS_SPEED_K * ( vx + vy + wz_term);
    wheel_rpm[1] = CHASSIS_SPEED_K * ( vx - vy + wz_term);
    wheel_rpm[2] = CHASSIS_SPEED_K * (-vx - vy + wz_term);
    wheel_rpm[3] = CHASSIS_SPEED_K * (-vx + vy + wz_term);

    /* 四轮等比例去饱和限幅：保证“小陀螺 + 满杆平移”时运动方向矢量不畸变跑偏 */
    fp32 max_abs = 0.0f;
    for (uint8_t i = 0; i < 4u; i++)
    {
        fp32 a = fabsf(wheel_rpm[i]);
        if (a > max_abs)
        {
            max_abs = a;
        }
    }
    fp32 scale = (max_abs > CHASSIS_WHEEL_MAX_RPM && max_abs > 1.0f) ? (CHASSIS_WHEEL_MAX_RPM / max_abs) : 1.0f;

    for (uint8_t i = 0; i < 4u; i++)
    {
        c->chassis_motor[i].speed_rpm_set = wheel_rpm[i] * scale;
    }
}

static void calculate_chassis_motor_current(chassis_para_t *c)
{
    fp32 cur[4];
    fp32 total_abs_cur = 0.0f;

    for (uint8_t i = 0; i < 4u; i++)
    {
        c->chassis_motor[i].speed_rpm = get_chassis_motor_measure_point(i)->speed_rpm;
        cur[i] = PID_calc(&c->chassis_motor[i].speed_pid,
                          (fp32)c->chassis_motor[i].speed_rpm,
                          c->chassis_motor[i].speed_rpm_set);
        total_abs_cur += fabsf(cur[i]);
    }

    /* 底盘总电流功率预算等比例限幅 */
    fp32 cur_scale = (total_abs_cur > CHASSIS_TOTAL_CUR_LIMIT && total_abs_cur > 1.0f)
                     ? (CHASSIS_TOTAL_CUR_LIMIT / total_abs_cur) : 1.0f;

    for (uint8_t i = 0; i < 4u; i++)
    {
        c->chassis_motor[i].give_current = (int16_t)(cur[i] * cur_scale);
    }
}

static void f_CMDShootMotorCurrent(chassis_para_t *chassis_set_mode_point)
{
    if (chassis_set_mode_point->chassis_mode == CHASSIS_NO_MOVE || rc_is_lost() || RC_data_is_error())
    {
        CAN_cmd_shoot_motor(0, 0, 0, 0);
        for (uint8_t i = 0; i < 4u; i++)
        {
            PID_clear(&chassis_set_mode_point->chassis_motor[i].speed_pid);
            chassis_set_mode_point->chassis_motor[i].give_current = 0;
        }
        PID_clear(&chassis_set_mode_point->follow_pid);
    }
    else
    {
        calculate_chassis_motor_current(chassis_set_mode_point);
        CAN_cmd_shoot_motor(chassis_set_mode_point->chassis_motor[0].give_current,
                            chassis_set_mode_point->chassis_motor[1].give_current,
                            chassis_set_mode_point->chassis_motor[2].give_current,
                            chassis_set_mode_point->chassis_motor[3].give_current);
    }
}

chassis_mode_e get_chassis_mode(void)
{
    return chassis_para.chassis_mode;
}

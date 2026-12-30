#include "FreeRTOS.h"
#include "task.h"
#include "cmsis_os.h"
#include "main.h"
#include "Shoot.h"
#include "remote_control.h"
#include <stdbool.h>
#include "Button.h"
#include "bsp_buzzer.h"
#include "Motor.h"
#include "CAN_receive.h"
#include "pid.h"
#include "vofa.h"
#include "INS_task.h"
#include "dm_task.h"
#include <math.h>



uint8_t us_LoadNumber = 0;
uint8_t us_CH3cnt = 0, us_ButtonCnt = 0;
uint8_t us_IDLEcnt = 0;

/* 摩擦轮状态与控制变量（CAN2 ID 1 / ID 2） */
volatile bool b_FricStatus = false;
volatile bool b_FricReady = false;
volatile fp32 f_FricTargetRPM = 0.0f;
volatile fp32 f_FricActualSpeedMps = 0.0f;

static pid_type_def fric_pid[2];
static const fp32 fric_pid_param[3] = {FRIC_PID_KP, FRIC_PID_KI, FRIC_PID_KD};
static const motor_measure_t *pm_FricMotor1 = NULL;  // CAN2 ID 1 (0x201)
static const motor_measure_t *pm_FricMotor2 = NULL;  // CAN2 ID 2 (0x202)
static uint8_t  us_CH5HoldStatus = CH5_NOTHOLD;
static bool     s_last_fric_status = false;
static uint16_t ui_CH5_TIM = 0;
static uint16_t ui_FricRunMs = 0;
#if FRIC_SIN_TEST_ENABLE
static fp32     f_FricSinTime = 0.0f;
#endif

void f_Servo_Load(void);
void f_Servo_Reload(void);

#define DO   262   // 中音 do
#define RE   294
#define MI   330
#define FA   349
#define SOL  392
#define LA   440
#define SI   494
#define DO_H 523   // 高音 do
#define REST 0     // 休止符
#define RE_H   587
#define MI_H   659
#define FA_H   698
#define SOL_H  784
#define LA_H   880
#define SI_H   988

extern TIM_HandleTypeDef htim4;

typedef struct { uint16_t freq; uint16_t dur; } Note_t;

const Note_t VexStart[] = {
    {SOL,150},{SOL,150},{SOL,150},{DO_H,500},
    {REST,150},
    {SOL,150},{SOL,150},{SOL,150},{MI_H,500},
    {REST,150},
    {DO,120},{RE,120},{MI,120},{FA,120},
    {SOL,120},{LA,120},{SI,120},
    {DO_H,800},
    {REST,400},
};

/* 非阻塞蜂鸣器状态/故障提示音引擎（云台板高音 1300Hz “滴”，与底盘板低音 600Hz “嘟”明显区分）：
 * - 开机开始校准：1 短音 (80ms)
 * - IMU 校准完成：2 短音 (80+80ms)
 * - 切上档自瞄但视觉离线：1 次双音下滑 (1300Hz -> 900Hz)
 * - 硬件故障（每 2s 循环播报最高优先级）：3短=双板CAN断联(0x303) / 2短=达妙掉线或报错 / 4短=摩擦轮掉线 */
#define GIMBAL_BEEP_FREQ_HZ     1300u
#define GIMBAL_BEEP_LOW_HZ      900u
#define GIMBAL_BEEP_ON_MS       80u
#define GIMBAL_BEEP_GAP_MS      80u
#define GIMBAL_FAULT_PERIOD_MS  2000u

typedef struct
{
    uint16_t freq;
    uint16_t dur_ms;
} buzzer_step_t;

static buzzer_step_t s_beep_seq[8];
static uint8_t  s_beep_len = 0u;
static uint8_t  s_beep_idx = 0u;
static uint16_t s_beep_rem_ms = 0u;
static uint8_t  s_imu_beep_done = 0u;
static uint8_t  s_last_s0 = 0u;
static uint16_t s_fault_timer_ms = 0u;

static void buzzer_set_freq(uint16_t freq)
{
    if (freq == 0u)
    {
        __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_3, 0u);
    }
    else
    {
        uint32_t arr = 1000000UL / (uint32_t)freq - 1UL;
        __HAL_TIM_SET_COUNTER(&htim4, 0u);
        __HAL_TIM_SET_AUTORELOAD(&htim4, arr);
        __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_3, arr / 10UL); /* 10% 轻声占空比，清晰不刺耳 */
    }
}

static void Buzzer_Play_Seq(const buzzer_step_t *seq, uint8_t len)
{
    if (len == 0u || len > 8u)
    {
        s_beep_len = 0u;
        s_beep_idx = 0u;
        s_beep_rem_ms = 0u;
        buzzer_set_freq(REST);
        return;
    }
    for (uint8_t i = 0u; i < len; i++)
    {
        s_beep_seq[i] = seq[i];
    }
    s_beep_len = len;
    s_beep_idx = 0u;
    s_beep_rem_ms = s_beep_seq[0].dur_ms;
    buzzer_set_freq(s_beep_seq[0].freq);
}

static void Buzzer_Play_Short_Beeps(uint8_t count)
{
    buzzer_step_t seq[8];
    uint8_t n = 0u;
    if (count > 4u) count = 4u;
    for (uint8_t i = 0u; i < count; i++)
    {
        seq[n].freq = GIMBAL_BEEP_FREQ_HZ;
        seq[n].dur_ms = GIMBAL_BEEP_ON_MS;
        n++;
        if (i + 1u < count)
        {
            seq[n].freq = REST;
            seq[n].dur_ms = GIMBAL_BEEP_GAP_MS;
            n++;
        }
    }
    Buzzer_Play_Seq(seq, n);
}

void Buzzer_Music_Init(void)
{
    __HAL_TIM_SET_PRESCALER(&htim4, 83u);
    HAL_TIM_GenerateEvent(&htim4, TIM_EVENTSOURCE_UPDATE);
    HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_3);
    s_imu_beep_done = 0u;
    s_last_s0 = 0u;
    s_fault_timer_ms = 0u;
    Buzzer_Play_Short_Beeps(1u); /* 开机提示：响 1 下高音“滴”表示即将开始云台 IMU 校准 */
}

static void Buzzer_Music_Tick_1ms(const chassis_board_rx_t *down_snap)
{
    /* 1. 推进当前正在播放的音序 */
    if (s_beep_len > 0u)
    {
        if (s_beep_rem_ms > 1u)
        {
            s_beep_rem_ms--;
        }
        else
        {
            s_beep_idx++;
            if (s_beep_idx >= s_beep_len)
            {
                s_beep_len = 0u;
                s_beep_idx = 0u;
                s_beep_rem_ms = 0u;
                buzzer_set_freq(REST);
            }
            else
            {
                s_beep_rem_ms = s_beep_seq[s_beep_idx].dur_ms;
                buzzer_set_freq(s_beep_seq[s_beep_idx].freq);
            }
        }
    }

    /* 2. IMU 校准完成提示：高音“滴-滴”两声 */
    if (!s_imu_beep_done)
    {
        if (get_INS_cali_done())
        {
            s_imu_beep_done = 1u;
            s_fault_timer_ms = 1200u; /* 留 800ms 静音间隔后再启动故障巡检 */
            Buzzer_Play_Short_Beeps(2u);
        }
        return;
    }

#if BUZZER_FAULT_ALERT_ENABLE
    /* 3. 一次性视觉离线提示：右拨杆从非上档切到上档且视觉 0x0FF 离线时，双音下滑提示一次 */
    if (down_snap != NULL && !board_down_rc_is_lost())
    {
        if (down_snap->s0 == RC_SW_UP && s_last_s0 != RC_SW_UP && vision_is_lost() && s_beep_len == 0u)
        {
            static const buzzer_step_t vis_lost_seq[3] = {
                {GIMBAL_BEEP_FREQ_HZ, 90u},
                {REST,                30u},
                {GIMBAL_BEEP_LOW_HZ, 130u}
            };
            Buzzer_Play_Seq(vis_lost_seq, 3u);
            s_fault_timer_ms = 0u;
        }
        s_last_s0 = down_snap->s0;
    }

    /* 4. 按优先级检测云台硬件故障（P1 双板CAN断 -> P2 达妙掉线/报错 -> P3 摩擦轮掉线） */
    uint8_t fault_beeps = 0u;
    uint8_t dm_fault = (!dm4310_is_online(&dm_motor_4340, DM_OFFLINE_TIMEOUT_MS)
                        || !dm4310_is_online(&dm_motor_4310, DM_OFFLINE_TIMEOUT_MS)
                        || dm_motor_4340.para.state >= DM_STATE_CODE_ERR_MIN
                        || dm_motor_4310.para.state >= DM_STATE_CODE_ERR_MIN) ? 1u : 0u;
    uint8_t fric_fault = (!motor_is_online(pm_FricMotor1, MOTOR_OFFLINE_TIMEOUT_MS)
                          || !motor_is_online(pm_FricMotor2, MOTOR_OFFLINE_TIMEOUT_MS)) ? 1u : 0u;

    if (board_down_rc_is_lost())
    {
        fault_beeps = 3u;
    }
    else if (dm_fault)
    {
        fault_beeps = 2u;
    }
    else if (fric_fault)
    {
        fault_beeps = 4u;
    }

    if (fault_beeps == 0u)
    {
        s_fault_timer_ms = GIMBAL_FAULT_PERIOD_MS; /* 故障清零后复位，下次新故障立即响 */
    }
    else if (s_beep_len == 0u)
    {
        if (s_fault_timer_ms >= GIMBAL_FAULT_PERIOD_MS)
        {
            s_fault_timer_ms = 0u;
            Buzzer_Play_Short_Beeps(fault_beeps);
        }
        else
        {
            s_fault_timer_ms++;
        }
    }
#else
    (void)down_snap;
#endif
}

static void fric_motor_init(void)
{
    pm_FricMotor1 = get_shoot_motor_measure_point(0);  // CAN2 0x201 (ID 1)
    pm_FricMotor2 = get_shoot_motor_measure_point(1);  // CAN2 0x202 (ID 2)

    PID_init(&fric_pid[0], PID_POSITION, fric_pid_param, FRIC_PID_MAX_OUT, FRIC_PID_MAX_IOUT);
    PID_init(&fric_pid[1], PID_POSITION, fric_pid_param, FRIC_PID_MAX_OUT, FRIC_PID_MAX_IOUT);

    b_FricStatus = false;
    s_last_fric_status = false;
    b_FricReady = false;
    f_FricTargetRPM = 0.0f;
    us_CH5HoldStatus = CH5_NOTHOLD;
    ui_CH5_TIM = 0;
    ui_FricRunMs = 0;

    CAN_cmd_shoot(0, 0, 0);
}

static void fric_force_stop(void)
{
    b_FricStatus = false;
    s_last_fric_status = false;
    b_FricReady = false;
    f_FricTargetRPM = 0.0f;
    us_CH5HoldStatus = CH5_NOTHOLD;
    ui_CH5_TIM = 0;
    ui_FricRunMs = 0;

    PID_clear(&fric_pid[0]);
    PID_clear(&fric_pid[1]);
    CAN_cmd_shoot(0, 0, 0);
}

/* 长按 CH5 (底盘转发 0x303 的 ch4) 满 500ms 开启摩擦轮，松开立即关闭 */
static void fric_update_ch5_state(int16_t ch5)
{
    switch (us_CH5HoldStatus)
    {
        case CH5_NOTHOLD:
            b_FricStatus = false;
            ui_CH5_TIM = 0;
            if (ch5 > FRIC_CH5_HOLD_THRES)
            {
                us_CH5HoldStatus = CH5_HOLDING;
            }
            break;

        case CH5_HOLDING:
            b_FricStatus = false;
            if (ch5 <= FRIC_CH5_HOLD_THRES)
            {
                us_CH5HoldStatus = CH5_NOTHOLD;
                ui_CH5_TIM = 0;
            }
            else
            {
                ui_CH5_TIM += SHOOT_TASK_PERIOD_MS;
                if (ui_CH5_TIM >= FRIC_CH5_HOLD_MS)
                {
                    b_FricStatus = true;
                    us_CH5HoldStatus = CH5_SIGNALTOSHOOT;
                }
            }
            break;

        case CH5_SIGNALTOSHOOT:
            b_FricStatus = true;
            if (ch5 < FRIC_CH5_RELEASE_THRES)
            {
                b_FricStatus = false;
                us_CH5HoldStatus = CH5_NOTHOLD;
                ui_CH5_TIM = 0;
            }
            break;

        default:
            b_FricStatus = false;
            us_CH5HoldStatus = CH5_NOTHOLD;
            ui_CH5_TIM = 0;
            break;
    }
}

void Shoot_Task(void const * argument)
{
    (void)argument;
    chassis_board_rx_t down_snap;

    fric_motor_init();
    Buzzer_Music_Init();

    uint32_t prev_wake_tick = osKernelSysTick();

    for (;;)
    {
        int16_t cur1 = 0, cur2 = 0;
        float tx[10];

        get_chassis_board_rx_snapshot(&down_snap);
        Buzzer_Music_Tick_1ms(&down_snap);

        /* 实时计算双摩擦轮平均实测转速换算出的当前出膛弹速 (m/s)，供 0x101 上报视觉 */
        {
            fp32 w1_now = FRIC_M1_DIR * (fp32)pm_FricMotor1->speed_rpm;
            fp32 w2_now = FRIC_M2_DIR * (fp32)pm_FricMotor2->speed_rpm;
            fp32 avg_rpm = 0.5f * (w1_now + w2_now);
            if (avg_rpm < 0.0f) avg_rpm = 0.0f;
            f_FricActualSpeedMps = avg_rpm * FRIC_RPM_TO_MPS;
        }

        /* 最高优先级：双板 0x303 断联、底盘遥控失联/急停 或 云台 IMU 校准未完成时立即断摩擦轮输出 */
        if (board_down_rc_is_lost()
            || down_snap.safe_stop
            || down_snap.s0 == RC_SW_DOWN
            || !get_INS_cali_done())
        {
            fric_force_stop();
#if FRIC_SIN_TEST_ENABLE
            f_FricSinTime = 0.0f;
#endif
        }
        else
        {
            fric_update_ch5_state(down_snap.ch4);

            if (!b_FricStatus)
            {
                s_last_fric_status = false;
                b_FricReady = false;
                ui_FricRunMs = 0;
                f_FricTargetRPM = 0.0f;
#if FRIC_SIN_TEST_ENABLE
                f_FricSinTime = 0.0f;
#endif
                PID_clear(&fric_pid[0]);
                PID_clear(&fric_pid[1]);
                CAN_cmd_shoot(0, 0, 0);
            }
            else
            {
                /* 热重启转速衔接：若摩擦轮仍在惯性滑行，以当前实测转速作为斜坡起点，避免从 0 起步产生 -16384 反向急刹 */
                if (!s_last_fric_status)
                {
                    fp32 w1 = FRIC_M1_DIR * (fp32)pm_FricMotor1->speed_rpm;
                    fp32 w2 = FRIC_M2_DIR * (fp32)pm_FricMotor2->speed_rpm;
                    fp32 coast_rpm = (w1 < w2) ? w1 : w2;
                    if (coast_rpm < 0.0f) coast_rpm = 0.0f;
                    if (coast_rpm > FRIC_TARGET_RPM) coast_rpm = FRIC_TARGET_RPM;
                    f_FricTargetRPM = coast_rpm;
                    s_last_fric_status = true;
                }

                if (ui_FricRunMs < FRIC_READY_DELAY_MS)
                {
                    ui_FricRunMs += SHOOT_TASK_PERIOD_MS;
                }

#if FRIC_SIN_TEST_ENABLE
                f_FricTargetRPM = FRIC_SIN_OFFSET_RPM
                                + FRIC_SIN_AMP_RPM * sinf(2.0f * 3.14159265f * FRIC_SIN_FREQ_HZ * f_FricSinTime);
                f_FricSinTime += 0.001f;
#else
                if (f_FricTargetRPM < FRIC_TARGET_RPM)
                {
                    f_FricTargetRPM += FRIC_RAMP_STEP_RPM;
                    if (f_FricTargetRPM > FRIC_TARGET_RPM)
                        f_FricTargetRPM = FRIC_TARGET_RPM;
                }
                else if (f_FricTargetRPM > FRIC_TARGET_RPM)
                {
                    f_FricTargetRPM -= FRIC_RAMP_STEP_RPM;
                    if (f_FricTargetRPM < FRIC_TARGET_RPM)
                        f_FricTargetRPM = FRIC_TARGET_RPM;
                }
#endif

#if FRIC_SPEED_CHECK_ENABLE
                /* 可选：闭环双轮在线与真实转速达标/掉速联锁 */
                uint8_t m1_ok = motor_is_online(pm_FricMotor1, MOTOR_OFFLINE_TIMEOUT_MS);
                uint8_t m2_ok = motor_is_online(pm_FricMotor2, MOTOR_OFFLINE_TIMEOUT_MS);
                fp32 spd1 = FRIC_M1_DIR * (fp32)pm_FricMotor1->speed_rpm;
                fp32 spd2 = FRIC_M2_DIR * (fp32)pm_FricMotor2->speed_rpm;
                fp32 ready_rpm = FRIC_READY_SPEED_RATIO * FRIC_TARGET_RPM;
                fp32 drop_rpm  = FRIC_STALL_DROP_RATIO * FRIC_TARGET_RPM;

                if (!m1_ok || !m2_ok || spd1 < drop_rpm || spd2 < drop_rpm)
                {
                    b_FricReady = false;
                }
                else if (ui_FricRunMs >= FRIC_READY_DELAY_MS && spd1 >= ready_rpm && spd2 >= ready_rpm)
                {
                    b_FricReady = true;
                }
#else
                /* 默认与 main 一致：摩擦轮启动满 FRIC_READY_DELAY_MS (500ms) 即放行拨弹，不做掉速切断 */
                b_FricReady = (ui_FricRunMs >= FRIC_READY_DELAY_MS);
#endif

                cur1 = (int16_t)PID_calc(&fric_pid[0],
                                         (fp32)pm_FricMotor1->speed_rpm,
                                         FRIC_M1_DIR * f_FricTargetRPM);
                cur2 = (int16_t)PID_calc(&fric_pid[1],
                                         (fp32)pm_FricMotor2->speed_rpm,
                                         FRIC_M2_DIR * f_FricTargetRPM);

                CAN_cmd_shoot(cur1, cur2, 0);
            }
        }

        tx[0] = FRIC_M1_DIR * f_FricTargetRPM;
        tx[1] = (fp32)pm_FricMotor1->speed_rpm;
        tx[2] = (fp32)cur1;
        tx[3] = (fp32)pm_FricMotor1->given_current;

        tx[4] = FRIC_M2_DIR * f_FricTargetRPM;
        tx[5] = (fp32)pm_FricMotor2->speed_rpm;
        tx[6] = (fp32)cur2;
        tx[7] = (fp32)pm_FricMotor2->given_current;

        tx[8] = tx[0] - tx[1];
        tx[9] = tx[1] + tx[5];

        vofa_transmit(tx);

        osDelayUntil(&prev_wake_tick, SHOOT_TASK_PERIOD_MS);
    }
}

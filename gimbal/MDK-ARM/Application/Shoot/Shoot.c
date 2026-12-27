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
#include <math.h>



uint8_t us_LoadNumber = 0;
uint8_t us_CH3cnt = 0, us_ButtonCnt = 0;
uint8_t us_IDLEcnt = 0;

/* 摩擦轮状态与控制变量（CAN2 ID 1 / ID 2） */
volatile bool b_FricStatus = false;
volatile bool b_FricReady = false;
volatile fp32 f_FricTargetRPM = 0.0f;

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

/* 非阻塞开机提示音状态机：消除原阻塞 3.5s 导致电机无 0 电流守护的问题 */
static uint16_t s_music_idx = 0;
static uint16_t s_music_rem_ms = 0;
static uint8_t  s_music_gap = 0;
static uint8_t  s_music_playing = 0;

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
        __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_3, arr / 2UL);
    }
}

void Buzzer_Music_Init(void)
{
    __HAL_TIM_SET_PRESCALER(&htim4, 83u);
    HAL_TIM_GenerateEvent(&htim4, TIM_EVENTSOURCE_UPDATE);
    HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_3);
    s_music_idx = 0u;
    s_music_gap = 0u;
    s_music_playing = 1u;
    s_music_rem_ms = VexStart[0].dur;
    buzzer_set_freq(VexStart[0].freq);
}

static void Buzzer_Music_Tick_1ms(void)
{
    if (!s_music_playing)
    {
        return;
    }
    if (s_music_rem_ms > 1u)
    {
        s_music_rem_ms--;
        return;
    }
    if (!s_music_gap)
    {
        s_music_gap = 1u;
        s_music_rem_ms = 20u;
        buzzer_set_freq(REST);
    }
    else
    {
        s_music_gap = 0u;
        s_music_idx++;
        if (s_music_idx >= (uint16_t)(sizeof(VexStart) / sizeof(VexStart[0])))
        {
            s_music_playing = 0u;
            buzzer_set_freq(REST);
        }
        else
        {
            s_music_rem_ms = VexStart[s_music_idx].dur;
            buzzer_set_freq(VexStart[s_music_idx].freq);
        }
    }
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

/* 长按 CH5 (rc.ch[4]) 满 500ms 开启摩擦轮，松开立即关闭 */
static void fric_update_ch5_state(const RC_ctrl_t *rc)
{
    int16_t ch5 = rc->rc.ch[SHOOT_CONTROL_CHANNEL];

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
    const RC_ctrl_t *rc = get_remote_control_point();

    fric_motor_init();
    Buzzer_Music_Init();

    uint32_t prev_wake_tick = osKernelSysTick();

    for (;;)
    {
        int16_t cur1 = 0, cur2 = 0;
        float tx[10];

        Buzzer_Music_Tick_1ms();
        rc = get_remote_control_point();

        /* 最高优先级：遥控器下电、断联或数据出错时立即断输出 */
        if (rc_is_lost()
            || RC_data_is_error()
            || rc->rc.s[GLOBAL_STOP_CHANNEL] == RC_SW_DOWN)
        {
            fric_force_stop();
#if FRIC_SIN_TEST_ENABLE
            f_FricSinTime = 0.0f;
#endif
        }
        else
        {
            fric_update_ch5_state(rc);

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

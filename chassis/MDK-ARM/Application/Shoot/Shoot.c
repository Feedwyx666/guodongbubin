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

uint8_t us_LoadNumber = 0;
uint8_t us_CH3cnt = 0, us_ButtonCnt = 0;
uint8_t us_IDLEcnt = 0;

/* 摩擦轮（云台 CAN2）与拨弹（底盘 CAN1 ID 6）状态及控制变量 */
volatile bool b_FricStatus = false;
volatile bool b_TriggerStatus = false;
volatile trigger_state_e e_TriggerState = TRIGGER_STATE_IDLE;
volatile fp32 f_FricTargetRPM = 0.0f;
volatile fp32 f_TriggerTargetRPM = 0.0f;
volatile int16_t s_TriggerGiveCurrent = 0;
volatile int16_t s_Fric1GiveCurrent = 0;

static pid_type_def trigger_pid;
static const fp32 trigger_pid_param[3] = {TRIGGER_PID_KP, TRIGGER_PID_KI, TRIGGER_PID_KD};

static const motor_measure_t *pm_TriggerMotor = NULL;  // CAN1 ID 6 (0x206)

static uint16_t ui_TriggerStallMs = 0;
static uint16_t ui_TriggerRevMs = 0;
static uint16_t ui_TriggerNormalMs = 0;
static uint8_t  uc_TriggerRetryCnt = 0;

void f_Servo_Load(void);
void f_Servo_Reload(void);

#define DO     262   // 中音 do
#define RE     294
#define MI     330
#define FA     349
#define SOL    392
#define LA     440
#define SI     494
#define DO_H   523   // 高音 do
#define REST   0     // 休止符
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

/* 非阻塞开机提示音状态机：避免原阻塞 3.5s 期间拨弹电机失去 0 电流持续守护 */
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

static void trigger_reset_state(void)
{
    b_TriggerStatus = false;
    e_TriggerState = TRIGGER_STATE_IDLE;
    f_TriggerTargetRPM = 0.0f;
    s_TriggerGiveCurrent = 0;
    ui_TriggerStallMs = 0;
    ui_TriggerRevMs = 0;
    ui_TriggerNormalMs = 0;
    uc_TriggerRetryCnt = 0;
    PID_clear(&trigger_pid);
}

static void shoot_motor_init(void)
{
    pm_TriggerMotor = get_trigger_motor_measure_point(); // CAN1 0x206 (ID 6)
    PID_init(&trigger_pid, PID_POSITION, trigger_pid_param, TRIGGER_PID_MAX_OUT, TRIGGER_PID_MAX_IOUT);

    b_FricStatus = false;
    f_FricTargetRPM = 0.0f;
    s_Fric1GiveCurrent = 0;
    trigger_reset_state();

    /* 双板模式：底盘 CAN2 已专用于双板通信，底盘不再调用 CAN_cmd_shoot，仅控制 CAN1 ID 6 拨弹 */
    CAN_cmd_trigger(0);
}

static void shoot_force_stop(void)
{
    b_FricStatus = false;
    f_FricTargetRPM = 0.0f;
    s_Fric1GiveCurrent = 0;
    trigger_reset_state();

    CAN_cmd_trigger(0);
}

void Shoot_Task(void const * argument)
{
    (void)argument;
    shoot_motor_init();
    Buzzer_Music_Init();

    uint32_t prev_wake_tick = osKernelSysTick();

    for (;;)
    {
        int16_t cur_trigger = 0;
        gimbal_board_rx_t up_snap;
        const RC_ctrl_t *rc = get_remote_control_point();

        Buzzer_Music_Tick_1ms();
        get_gimbal_board_rx_snapshot(&up_snap);

        /* 最高优先级：底盘本地遥控失联/急停 或 云台0x302通信断联 -> 立即断拨弹电流 */
        if (rc == NULL
            || rc_is_lost()
            || RC_data_is_error()
            || rc->rc.s[GLOBAL_STOP_CHANNEL] == RC_SW_DOWN
            || board_rc_is_lost()
            || up_snap.safe_stop)
        {
            shoot_force_stop();
        }
        else if (!up_snap.fric_ready)
        {
            /* 云台摩擦轮未启动满 0.5s 或已松手关闭 -> 立即停拨弹并复位堵转状态 */
            b_FricStatus = false;
            trigger_reset_state();
            CAN_cmd_trigger(0);
        }
#if AIMBOT_AUTO_FIRE_ENABLE
        else if (rc->rc.s[GLOBAL_STOP_CHANNEL] == RC_SW_UP)
        {
            vision_cmd_t vc_snap;
            get_vision_cmd_snapshot(&vc_snap);
            if (vision_is_lost() || !vc_snap.control || !vc_snap.shoot)
            {
                b_FricStatus = true;
                trigger_reset_state();
                CAN_cmd_trigger(0);
                osDelayUntil(&prev_wake_tick, SHOOT_TASK_PERIOD_MS);
                continue;
            }
            goto trigger_online_check;
        }
#endif
        else
        {
#if AIMBOT_AUTO_FIRE_ENABLE
trigger_online_check:
#endif
            if (!motor_is_online(pm_TriggerMotor, MOTOR_OFFLINE_TIMEOUT_MS))
            {
                /* 拨弹电机掉线保护：清零电流与积分，避免静止旧转速误判为连续堵转锁死或重连瞬间满电流暴冲 */
                b_FricStatus = true;
                b_TriggerStatus = false;
                e_TriggerState = TRIGGER_STATE_IDLE;
                f_TriggerTargetRPM = 0.0f;
                s_TriggerGiveCurrent = 0;
                ui_TriggerStallMs = 0;
                ui_TriggerRevMs = 0;
                ui_TriggerNormalMs = 0;
                PID_clear(&trigger_pid);
                CAN_cmd_trigger(0);
                osDelayUntil(&prev_wake_tick, SHOOT_TASK_PERIOD_MS);
                continue;
            }
            /* 云台摩擦轮已就绪且拨弹电机在线，启动 CAN1 ID 6 拨弹 + 堵转自动退弹 */
            b_FricStatus = true;

            if (e_TriggerState == TRIGGER_STATE_IDLE)
            {
                e_TriggerState = TRIGGER_STATE_RUN;
                ui_TriggerStallMs = 0;
                ui_TriggerNormalMs = 0;
            }

            switch (e_TriggerState)
            {
                case TRIGGER_STATE_RUN:
                {
                    int16_t spd = pm_TriggerMotor->speed_rpm;
                    int16_t abs_spd = (spd >= 0) ? spd : -spd;

                    b_TriggerStatus = true;
                    f_TriggerTargetRPM = TRIGGER_DIR * TRIGGER_TARGET_RPM;
                    cur_trigger = (int16_t)PID_calc(&trigger_pid,
                                                    (fp32)spd,
                                                    f_TriggerTargetRPM);
                    int16_t abs_cur = (cur_trigger >= 0) ? cur_trigger : -cur_trigger;

                    /* 堵转判定：低速 + 大电流持续超过 TRIGGER_STALL_TIME_MS */
                    if (abs_spd < TRIGGER_STALL_RPM_THRES && abs_cur > TRIGGER_STALL_CUR_THRES)
                    {
                        ui_TriggerStallMs += SHOOT_TASK_PERIOD_MS;
                        ui_TriggerNormalMs = 0;

                        if (ui_TriggerStallMs >= TRIGGER_STALL_TIME_MS)
                        {
                            ui_TriggerStallMs = 0;
                            uc_TriggerRetryCnt++;
                            PID_clear(&trigger_pid);

                            if (uc_TriggerRetryCnt > TRIGGER_MAX_RETRY)
                            {
                                e_TriggerState = TRIGGER_STATE_LOCKED;
                                b_TriggerStatus = false;
                                cur_trigger = 0;
                            }
                            else
                            {
                                e_TriggerState = TRIGGER_STATE_REVERSE;
                                ui_TriggerRevMs = 0;
                                cur_trigger = 0;
                            }
                        }
                    }
                    else
                    {
                        ui_TriggerStallMs = 0;
                        if (uc_TriggerRetryCnt > 0)
                        {
                            ui_TriggerNormalMs += SHOOT_TASK_PERIOD_MS;
                            if (ui_TriggerNormalMs >= TRIGGER_CLEAR_RETRY_MS)
                            {
                                uc_TriggerRetryCnt = 0;
                                ui_TriggerNormalMs = 0;
                            }
                        }
                    }
                    break;
                }

                case TRIGGER_STATE_REVERSE:
                    b_TriggerStatus = true;
                    f_TriggerTargetRPM = -TRIGGER_DIR * TRIGGER_REVERSE_RPM;
                    cur_trigger = (int16_t)PID_calc(&trigger_pid,
                                                    (fp32)pm_TriggerMotor->speed_rpm,
                                                    f_TriggerTargetRPM);
                    ui_TriggerRevMs += SHOOT_TASK_PERIOD_MS;
                    if (ui_TriggerRevMs >= TRIGGER_REVERSE_MS)
                    {
                        ui_TriggerRevMs = 0;
                        ui_TriggerStallMs = 0;
                        ui_TriggerNormalMs = 0;
                        PID_clear(&trigger_pid);
                        e_TriggerState = TRIGGER_STATE_RUN;
                        cur_trigger = 0;
                    }
                    break;

                case TRIGGER_STATE_LOCKED:
                default:
                    b_TriggerStatus = false;
                    f_TriggerTargetRPM = 0.0f;
                    PID_clear(&trigger_pid);
                    cur_trigger = 0;
                    break;
            }

            s_TriggerGiveCurrent = cur_trigger;
            CAN_cmd_trigger(cur_trigger);
        }

        osDelayUntil(&prev_wake_tick, SHOOT_TASK_PERIOD_MS);
    }
}

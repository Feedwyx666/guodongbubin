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

/* 摩擦轮（CAN2 ID 1 / ID 2）与拨弹（CAN1 ID 6）状态及控制变量 */
volatile bool b_FricStatus = false;
volatile bool b_TriggerStatus = false;
volatile trigger_state_e e_TriggerState = TRIGGER_STATE_IDLE;
volatile fp32 f_FricTargetRPM = 0.0f;
volatile fp32 f_TriggerTargetRPM = 0.0f;
volatile int16_t s_TriggerGiveCurrent = 0;
volatile int16_t s_Fric1GiveCurrent = 0;

static pid_type_def fric_pid[2];
static pid_type_def trigger_pid;
static const fp32 fric_pid_param[3]    = {FRIC_PID_KP, FRIC_PID_KI, FRIC_PID_KD};
static const fp32 trigger_pid_param[3] = {TRIGGER_PID_KP, TRIGGER_PID_KI, TRIGGER_PID_KD};

static const motor_measure_t *pm_FricMotor1   = NULL;  // CAN2 ID 1 (0x201)
static const motor_measure_t *pm_FricMotor2   = NULL;  // CAN2 ID 2 (0x202)
static const motor_measure_t *pm_TriggerMotor = NULL;  // CAN1 ID 6 (0x206)

static uint8_t  us_CH5HoldStatus = CH5_NOTHOLD;
static uint16_t ui_CH5_TIM = 0;
static uint16_t ui_TriggerDelayMs = 0;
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

void Buzzer_Music_Init(void)
{
    __HAL_TIM_SET_PRESCALER(&htim4, 83);
    HAL_TIM_GenerateEvent(&htim4, TIM_EVENTSOURCE_UPDATE);
}

void Buzzer_Play(uint16_t freq, uint16_t dur_ms)
{
    if (freq == 0) {
        __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_3, 0);
    } else {
        uint32_t arr = 1000000UL / freq - 1;
        __HAL_TIM_SET_COUNTER(&htim4, 0);
        __HAL_TIM_SET_AUTORELOAD(&htim4, arr);
        __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_3, arr / 2);
    }
    osDelay(dur_ms);
}

typedef struct { uint16_t freq; uint16_t dur; } Note_t;

const Note_t Twinkle[] = {
    {DO,400},{DO,400},{SOL,400},{SOL,400},{LA,400},{LA,400},{SOL,800},
    {FA,400},{FA,400},{MI,400},{MI,400},{RE,400},{RE,400},{DO,800},
    {SOL,400},{SOL,400},{FA,400},{FA,400},{MI,400},{MI,400},{RE,800},
    {SOL,400},{SOL,400},{FA,400},{FA,400},{MI,400},{MI,400},{RE,800},
    {DO,400},{DO,400},{SOL,400},{SOL,400},{LA,400},{LA,400},{SOL,800},
    {FA,400},{FA,400},{MI,400},{MI,400},{RE,400},{RE,400},{DO,800},
};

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

void Music_Play(const Note_t *song, uint16_t len)
{
    for (uint16_t i = 0; i < len; i++) {
        Buzzer_Play(song[i].freq, song[i].dur);
        Buzzer_Play(REST, 20);
    }
    __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_3, 0);
}

static void trigger_reset_state(void)
{
    b_TriggerStatus = false;
    e_TriggerState = TRIGGER_STATE_IDLE;
    f_TriggerTargetRPM = 0.0f;
    s_TriggerGiveCurrent = 0;
    ui_TriggerDelayMs = 0;
    ui_TriggerStallMs = 0;
    ui_TriggerRevMs = 0;
    ui_TriggerNormalMs = 0;
    uc_TriggerRetryCnt = 0;
    PID_clear(&trigger_pid);
}

static void shoot_motor_init(void)
{
    pm_FricMotor1   = get_shoot_motor_measure_point(0);  // CAN2 0x201 (ID 1)
    pm_FricMotor2   = get_shoot_motor_measure_point(1);  // CAN2 0x202 (ID 2)
    pm_TriggerMotor = get_trigger_motor_measure_point(); // CAN1 0x206 (ID 6)

    PID_init(&fric_pid[0], PID_POSITION, fric_pid_param, FRIC_PID_MAX_OUT, FRIC_PID_MAX_IOUT);
    PID_init(&fric_pid[1], PID_POSITION, fric_pid_param, FRIC_PID_MAX_OUT, FRIC_PID_MAX_IOUT);
    PID_init(&trigger_pid, PID_POSITION, trigger_pid_param, TRIGGER_PID_MAX_OUT, TRIGGER_PID_MAX_IOUT);

    b_FricStatus = false;
    f_FricTargetRPM = 0.0f;
    us_CH5HoldStatus = CH5_NOTHOLD;
    ui_CH5_TIM = 0;
    trigger_reset_state();

    CAN_cmd_shoot(0, 0, 0);
    CAN_cmd_trigger(0);
}

static void shoot_force_stop(void)
{
    b_FricStatus = false;
    f_FricTargetRPM = 0.0f;
    s_Fric1GiveCurrent = 0;
    us_CH5HoldStatus = CH5_NOTHOLD;
    ui_CH5_TIM = 0;
    trigger_reset_state();

    PID_clear(&fric_pid[0]);
    PID_clear(&fric_pid[1]);

    CAN_cmd_shoot(0, 0, 0);
    CAN_cmd_trigger(0);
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
                /* 未满 500ms 提前松手，取消本次触发 */
                us_CH5HoldStatus = CH5_NOTHOLD;
                ui_CH5_TIM = 0;
            }
            else
            {
                ui_CH5_TIM += SHOOT_TASK_PERIOD_MS;
                if (ui_CH5_TIM >= FRIC_CH5_HOLD_MS)
                {
                    /* 长按满 500ms：开启摩擦轮 */
                    b_FricStatus = true;
                    us_CH5HoldStatus = CH5_SIGNALTOSHOOT;
                }
            }
            break;

        case CH5_SIGNALTOSHOOT:
            b_FricStatus = true;
            if (ch5 < FRIC_CH5_RELEASE_THRES)
            {
                /* 松开拨轮，立即关闭摩擦轮和拨弹（发 0 电流） */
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
    const RC_ctrl_t *rc = get_remote_control_point();

    shoot_motor_init();
    Buzzer_Music_Init();
    Music_Play(VexStart, sizeof(VexStart) / sizeof(VexStart[0]));

    for (;;)
    {
        int16_t cur1 = 0, cur2 = 0, cur_trigger = 0;

        rc = get_remote_control_point();

        /* 最高优先级：遥控器下电、断联或数据出错时立即断输出 */
        if (rc_is_lost()
            || RC_data_is_error()
            || rc->rc.s[GLOBAL_STOP_CHANNEL] == RC_SW_DOWN)
        {
            shoot_force_stop();
        }
        else
        {
            /* 检测长按 CH5 (rc.ch[4]) 开启摩擦轮，松开立即关闭 */
            fric_update_ch5_state(rc);

            if (!b_FricStatus)
            {
                f_FricTargetRPM = 0.0f;
                s_Fric1GiveCurrent = 0;
                trigger_reset_state();

                PID_clear(&fric_pid[0]);
                PID_clear(&fric_pid[1]);

                CAN_cmd_shoot(0, 0, 0);
                CAN_cmd_trigger(0);
            }
            else
            {
                /* 1. 摩擦轮软启动斜坡 + 闭环速度控制 (CAN2 ID 1 & ID 2) */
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

                cur1 = (int16_t)PID_calc(&fric_pid[0],
                                         (fp32)pm_FricMotor1->speed_rpm,
                                         FRIC_M1_DIR * f_FricTargetRPM);
                cur2 = (int16_t)PID_calc(&fric_pid[1],
                                         (fp32)pm_FricMotor2->speed_rpm,
                                         FRIC_M2_DIR * f_FricTargetRPM);
                s_Fric1GiveCurrent = cur1;
                CAN_cmd_shoot(cur1, cur2, 0);

                /* 2. 摩擦轮启动满 0.5s 后再启动拨弹电机 (CAN1 ID 6)，带堵转检测与自动反转退弹 */
                if (ui_TriggerDelayMs < TRIGGER_START_DELAY_MS)
                {
                    ui_TriggerDelayMs += SHOOT_TASK_PERIOD_MS;
                    b_TriggerStatus = false;
                    e_TriggerState = TRIGGER_STATE_IDLE;
                    f_TriggerTargetRPM = 0.0f;
                    s_TriggerGiveCurrent = 0;
                    PID_clear(&trigger_pid);
                    CAN_cmd_trigger(0);
                }
                else
                {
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
                                        /* 连续退弹超限，停转保护直到松开 CH5 复位 */
                                        e_TriggerState = TRIGGER_STATE_LOCKED;
                                        b_TriggerStatus = false;
                                        cur_trigger = 0;
                                    }
                                    else
                                    {
                                        /* 进入反转退弹 */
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
                            /* 反转退弹 */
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
                            /* 连续堵转停机保护，发 0 电流等待松手重按 */
                            b_TriggerStatus = false;
                            f_TriggerTargetRPM = 0.0f;
                            PID_clear(&trigger_pid);
                            cur_trigger = 0;
                            break;
                    }

                    s_TriggerGiveCurrent = cur_trigger;
                    CAN_cmd_trigger(cur_trigger);
                }
            }
        }

        osDelay(SHOOT_TASK_PERIOD_MS);
    }
}

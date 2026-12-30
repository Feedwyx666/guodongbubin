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
#include "INS_task.h"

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

/* 非阻塞蜂鸣器状态/故障提示音引擎（底盘板低音 600Hz “嘟”，与云台板高音 1300Hz “滴”明显区分）：
 * - 开机开始校准：1 短音 (80ms)
 * - IMU 校准完成：2 短音 (80+80ms)
 * - 硬件故障（每 2s 循环播报最高优先级，无卡弹提示）：
 *     P1 双板CAN断联(0x301/0x302) -> 3 短音
 *     P2 Yaw 6020 掉线(0x205)     -> 2 短音
 *     P3 底盘 3508 任一掉线       -> 4 短音
 *     P4 拨弹 3508 掉线(0x206)    -> 1 长 + 2 短
 *     P5 遥控器未开/失联(可选)    -> 每 4s 1 轻长音 (350ms) */
#define CHASSIS_BEEP_FREQ_HZ    600u
#define CHASSIS_BEEP_ON_MS      80u
#define CHASSIS_BEEP_LONG_MS    300u
#define CHASSIS_BEEP_GAP_MS     80u
#define CHASSIS_FAULT_PERIOD_MS 2000u
#define CHASSIS_RC_PERIOD_MS    4000u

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
        seq[n].freq = CHASSIS_BEEP_FREQ_HZ;
        seq[n].dur_ms = CHASSIS_BEEP_ON_MS;
        n++;
        if (i + 1u < count)
        {
            seq[n].freq = REST;
            seq[n].dur_ms = CHASSIS_BEEP_GAP_MS;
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
    s_fault_timer_ms = 0u;
    Buzzer_Play_Short_Beeps(1u); /* 开机提示：响 1 下低音“嘟”表示即将开始底盘 IMU 校准 */
}

static void Buzzer_Music_Tick_1ms(void)
{
    /* 1. 推进当前音序 */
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

    /* 2. IMU 校准完成提示：低音“嘟-嘟”两声 */
    if (!s_imu_beep_done)
    {
        if (get_INS_cali_done())
        {
            s_imu_beep_done = 1u;
            s_fault_timer_ms = 1200u; /* 留 800ms 间隔再启动故障巡检 */
            Buzzer_Play_Short_Beeps(2u);
        }
        return;
    }

#if BUZZER_FAULT_ALERT_ENABLE
    /* 3. 按优先级检测底盘硬件故障 */
    uint8_t fault_code = 0u; /* 1:双板CAN(3短) 2:Yaw6020(2短) 3:麦轮3508(4短) 4:拨弹(1长2短) 5:遥控失联(每4s1长) */
    uint8_t wheel_offline = 0u;
    for (uint8_t i = 0u; i < 4u; i++)
    {
        if (!motor_is_online(get_chassis_motor_measure_point(i), MOTOR_OFFLINE_TIMEOUT_MS))
        {
            wheel_offline = 1u;
            break;
        }
    }

    if (board_rc_is_lost() || board_imu_is_lost())
    {
        fault_code = 1u;
    }
    else if (!motor_is_online(get_gimbal_motor_measure_point(0), MOTOR_OFFLINE_TIMEOUT_MS))
    {
        fault_code = 2u;
    }
    else if (wheel_offline)
    {
        fault_code = 3u;
    }
    else if (!motor_is_online(pm_TriggerMotor, MOTOR_OFFLINE_TIMEOUT_MS))
    {
        fault_code = 4u;
    }
#if BUZZER_RC_LOST_ALERT_ENABLE
    else if (rc_is_lost())
    {
        fault_code = 5u;
    }
#endif

    if (fault_code == 0u)
    {
        s_fault_timer_ms = CHASSIS_FAULT_PERIOD_MS;
    }
    else if (s_beep_len == 0u)
    {
        uint16_t period_ms = (fault_code == 5u) ? CHASSIS_RC_PERIOD_MS : CHASSIS_FAULT_PERIOD_MS;
        if (s_fault_timer_ms >= period_ms)
        {
            s_fault_timer_ms = 0u;
            if (fault_code == 1u)
            {
                Buzzer_Play_Short_Beeps(3u);
            }
            else if (fault_code == 2u)
            {
                Buzzer_Play_Short_Beeps(2u);
            }
            else if (fault_code == 3u)
            {
                Buzzer_Play_Short_Beeps(4u);
            }
            else if (fault_code == 4u)
            {
                static const buzzer_step_t trig_seq[5] = {
                    {CHASSIS_BEEP_FREQ_HZ, CHASSIS_BEEP_LONG_MS},
                    {REST,                 CHASSIS_BEEP_GAP_MS},
                    {CHASSIS_BEEP_FREQ_HZ, CHASSIS_BEEP_ON_MS},
                    {REST,                 CHASSIS_BEEP_GAP_MS},
                    {CHASSIS_BEEP_FREQ_HZ, CHASSIS_BEEP_ON_MS}
                };
                Buzzer_Play_Seq(trig_seq, 5u);
            }
            else if (fault_code == 5u)
            {
                static const buzzer_step_t rc_seq[1] = {
                    {CHASSIS_BEEP_FREQ_HZ, 350u}
                };
                Buzzer_Play_Seq(rc_seq, 1u);
            }
        }
        else
        {
            s_fault_timer_ms++;
        }
    }
#endif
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

/* 0 速主动电制动：非急停下松手或视觉 shoot=0 时立刻纯比例反推刹停（不反转不回弹），转速低于死区后断流防发热 */
static void trigger_active_brake(void)
{
    int16_t brake_cur = 0;
    if (pm_TriggerMotor != NULL && motor_is_online(pm_TriggerMotor, MOTOR_OFFLINE_TIMEOUT_MS))
    {
        int16_t spd = pm_TriggerMotor->speed_rpm;
        int16_t abs_spd = (spd >= 0) ? spd : -spd;
        if (abs_spd > TRIGGER_BRAKE_STOP_RPM)
        {
            fp32 out = -TRIGGER_BRAKE_KP * (fp32)spd;
            if (out >  TRIGGER_PID_MAX_OUT) out =  TRIGGER_PID_MAX_OUT;
            if (out < -TRIGGER_PID_MAX_OUT) out = -TRIGGER_PID_MAX_OUT;
            brake_cur = (int16_t)out;
        }
    }
    s_TriggerGiveCurrent = brake_cur;
    CAN_cmd_trigger(brake_cur);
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

        /* 最高优先级：底盘本地遥控失联/急停、云台0x302通信断联 或 底盘IMU校准未完成 -> 立即断拨弹电流 */
        if (rc == NULL
            || rc_is_lost()
            || RC_data_is_error()
            || rc->rc.s[GLOBAL_STOP_CHANNEL] == RC_SW_DOWN
            || board_rc_is_lost()
            || up_snap.safe_stop
            || !get_INS_cali_done())
        {
            shoot_force_stop();
        }
        else if (!up_snap.fric_ready)
        {
            /* 云台摩擦轮未启动满 0.5s 或已松手关闭 -> 立即主动电制动刹停并复位堵转状态 */
            b_FricStatus = false;
            trigger_reset_state();
            trigger_active_brake();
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
                trigger_active_brake();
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

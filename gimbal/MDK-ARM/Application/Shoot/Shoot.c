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

static void fric_motor_init(void)
{
    pm_FricMotor1 = get_shoot_motor_measure_point(0);  // CAN2 0x201 (ID 1)
    pm_FricMotor2 = get_shoot_motor_measure_point(1);  // CAN2 0x202 (ID 2)

    PID_init(&fric_pid[0], PID_POSITION, fric_pid_param, FRIC_PID_MAX_OUT, FRIC_PID_MAX_IOUT);
    PID_init(&fric_pid[1], PID_POSITION, fric_pid_param, FRIC_PID_MAX_OUT, FRIC_PID_MAX_IOUT);

    b_FricStatus = false;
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
    b_FricReady = false;
    f_FricTargetRPM = 0.0f;
    us_CH5HoldStatus = CH5_NOTHOLD;
    ui_CH5_TIM = 0;
    ui_FricRunMs = 0;

    PID_clear(&fric_pid[0]);
    PID_clear(&fric_pid[1]);
    CAN_cmd_shoot(0, 0, 0);
}

/* 参考 feibiao 工程：长按 CH5 (rc.ch[4]) 满 500ms 开启摩擦轮，松开立即关闭 */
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
                /* 松开摇杆/拨轮，立即关闭摩擦轮（主循环直接发 0 电流） */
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

    fric_motor_init();
    Buzzer_Music_Init();
    Music_Play(VexStart, sizeof(VexStart) / sizeof(VexStart[0]));

    for (;;)
    {
        int16_t cur1 = 0, cur2 = 0;
        float tx[10];

        rc = get_remote_control_point();

        /* 最高优先级：遥控器下电、断联或数据出错时立即断输出（仍照常发 VOFA 波形） */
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
            /* 检测长按 CH5 (rc.ch[4]) 开启摩擦轮，松开立即关闭 */
            fric_update_ch5_state(rc);

            if (!b_FricStatus)
            {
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
                if (ui_FricRunMs < FRIC_READY_DELAY_MS)
                {
                    ui_FricRunMs += SHOOT_TASK_PERIOD_MS;
                    b_FricReady = false;
                }
                else
                {
                    b_FricReady = true;
                }
#if FRIC_SIN_TEST_ENABLE
                /* 正弦目标转速测试：在 [OFFSET - AMP, OFFSET + AMP] 之间随时间变化 */
                f_FricTargetRPM = FRIC_SIN_OFFSET_RPM
                                + FRIC_SIN_AMP_RPM * sinf(2.0f * 3.14159265f * FRIC_SIN_FREQ_HZ * f_FricSinTime);
                f_FricSinTime += 0.001f;   // 任务周期 10ms = 0.01s
#else
                /* 软启动斜坡，防止起转瞬间拉低总线电压 */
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

        osDelay(1);
    }
}

#ifndef __SHOOT_H
#define __SHOOT_H

#include "struct_typedef.h"
#include <stdbool.h>

#define SHOOT_ERROR             0
#define SHOOT_PREPARING         1
#define SHOOT_IDLE              2
#define SHOOT_FRIC_ACCEL        3
#define SHOOT_FEEDING_FIRING    4
#define SHOOT_ROLLBACK          5
#define SHOOT_LOADING           6

/* 任务周期 (ms) */
#define SHOOT_TASK_PERIOD_MS    1u

/* 摩擦轮控制参数（CAN2 ID 1 & ID 2，对应 0x201 / 0x202，发帧 0x200） */
#define FRIC_TARGET_RPM         1000.0f     // 摩擦轮目标转速 (rpm)，与云台板保持一致
#define FRIC_RAMP_STEP_RPM      20.0f       // 软启动斜坡步进 (rpm / 1ms，约 0.45s 加速到 9000rpm)
#define FRIC_M1_DIR             (1.0f)      // CAN2 ID 1 旋转方向（反向可改为 -1.0f）
#define FRIC_M2_DIR             (-1.0f)     // CAN2 ID 2 旋转方向（与 ID 1 相反）

#define FRIC_PID_KP             8.0f
#define FRIC_PID_KI             0.8f
#define FRIC_PID_KD             0.0f
#define FRIC_PID_MAX_OUT        16384.0f
#define FRIC_PID_MAX_IOUT       2000.0f

/* 拨弹电机控制参数（CAN1 ID 6，对应反馈 0x206，发帧 0x1FF 字节 [2..3]） */
#define TRIGGER_START_DELAY_MS  500u        // 摩擦轮启动后延时 0.5s 再开始拨弹
#define TRIGGER_TARGET_RPM      1200.0f     // 拨弹电机目标转速 (rpm)，按实际射频与减速比调整
#define TRIGGER_DIR             (-1.0f)     // 拨弹旋转方向（反向可改为 1.0f）

#define TRIGGER_PID_KP          8.0f
#define TRIGGER_PID_KI          0.3f
#define TRIGGER_PID_KD          0.0f
#define TRIGGER_PID_MAX_OUT     16000.0f    // M2006 限幅 10000（若为 M3508 可改为 16384）
#define TRIGGER_PID_MAX_IOUT    2500.0f

/* 拨弹电机堵转保护参数（检测卡弹 -> 自动反转退弹 -> 连续堵转停机保护） */
#define TRIGGER_STALL_RPM_THRES 150         // 堵转转速判定阈值 (|speed_rpm| < 150)
#define TRIGGER_STALL_CUR_THRES 8000        // 堵转电流判定阈值 (|cur| > 6000)
#define TRIGGER_STALL_TIME_MS   250u        // 持续堵转触发退弹时长 (ms)
#define TRIGGER_REVERSE_RPM     1500.0f     // 反转退弹目标转速 (rpm)
#define TRIGGER_REVERSE_MS      200u        // 反转退弹持续时长 (ms)
#define TRIGGER_MAX_RETRY       3u          // 连续退弹最大次数，超过后停转保护直到松手重按
#define TRIGGER_CLEAR_RETRY_MS  500u        // 恢复正常拨弹满该时长后清零连续堵转计数 (ms)

/* 长按 CH5 (rc.ch[4]) 状态机 */
#define FRIC_CH5_HOLD_THRES     300         // 触发长按的拨轮阈值
#define FRIC_CH5_RELEASE_THRES  50          // 判定松手的拨轮阈值
#define FRIC_CH5_HOLD_MS        500u        // 长按触发时长 (ms)

/* 自瞄自动开火开关：0=手动拨轮开火(默认更安全)  1=自瞄开启且摩擦轮就绪时按视觉 shoot=1 门控拨弹 */
#define AIMBOT_AUTO_FIRE_ENABLE 0

typedef enum
{
    TRIGGER_STATE_IDLE = 0,     // 待机/停止
    TRIGGER_STATE_RUN,          // 正常拨弹
    TRIGGER_STATE_REVERSE,      // 堵转反转退弹中
    TRIGGER_STATE_LOCKED        // 连续堵转超限，停转保护（需松开 CH5 复位）
} trigger_state_e;

extern volatile bool b_FricStatus;
extern volatile bool b_TriggerStatus;
extern volatile trigger_state_e e_TriggerState;
extern volatile fp32 f_FricTargetRPM;
extern volatile fp32 f_TriggerTargetRPM;
extern volatile int16_t s_TriggerGiveCurrent;
extern volatile int16_t s_Fric1GiveCurrent;

#endif

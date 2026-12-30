#ifndef __SHOOT_H
#define __SHOOT_H

#include "struct_typedef.h"
#include <stdbool.h>

/* 任务周期 (ms) */
#define SHOOT_TASK_PERIOD_MS    1u

/* 拨弹电机控制参数（CAN1 ID 6，对应反馈 0x206，发帧 0x1FF 字节 [2..3]） */
#define TRIGGER_TARGET_RPM      1500.0f     // 拨弹电机目标转速 (rpm)，按实际射频与减速比调整
#define TRIGGER_DIR             (-1.0f)     // 拨弹旋转方向（反向可改为 1.0f）

#define TRIGGER_PID_KP          10.0f       // 提高起步与响应刚度，视觉 shoot=1 瞬间满力矩起速
#define TRIGGER_PID_KI          0.3f
#define TRIGGER_PID_KD          0.0f
#define TRIGGER_PID_MAX_OUT     16000.0f    // M3508 电流限幅
#define TRIGGER_PID_MAX_IOUT    2500.0f
#define TRIGGER_BRAKE_KP        8.0f       // 视觉 shoot=0 或松手时的 0 速主动电制动比例增益
#define TRIGGER_BRAKE_STOP_RPM  20          // 主动刹车转速低于此阈值 (rpm) 即切 0 电流防静止发热

/* 拨弹电机堵转保护参数（检测卡弹 -> 自动反转退弹 -> 连续堵转停机保护） */
#define TRIGGER_STALL_RPM_THRES 150         // 堵转转速判定阈值 (|speed_rpm| < 150)
#define TRIGGER_STALL_CUR_THRES 8000        // 堵转电流判定阈值 (|cur| > 8000)
#define TRIGGER_STALL_TIME_MS   250u        // 持续堵转触发退弹时长 (ms)
#define TRIGGER_REVERSE_RPM     1500.0f     // 反转退弹目标转速 (rpm)
#define TRIGGER_REVERSE_MS      200u        // 反转退弹持续时长 (ms)
#define TRIGGER_MAX_RETRY       3u          // 连续退弹最大次数，超过后停转保护直到松手重按
#define TRIGGER_CLEAR_RETRY_MS  500u        // 恢复正常拨弹满该时长后清零连续堵转计数 (ms)

/* 自瞄自动开火开关：0=手动拨轮开火(默认更安全)  1=自瞄开启且摩擦轮就绪时按视觉 shoot=1 门控拨弹 */
#define AIMBOT_AUTO_FIRE_ENABLE     1

/* 蜂鸣器硬件故障报警开关（开机校准提示音始终保留） */
#define BUZZER_FAULT_ALERT_ENABLE   1       // 1=开启硬件掉线报警  0=关闭
#define BUZZER_RC_LOST_ALERT_ENABLE 1       // 1=遥控器未开/失联时每 4s 轻响 1 声长音  0=关闭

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

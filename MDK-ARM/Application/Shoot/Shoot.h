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
#define FRIC_TARGET_RPM         1000.0f     // 摩擦轮目标转速 (rpm)，可按实际弹速调整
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
#define TRIGGER_TARGET_RPM      3000.0f     // 拨弹电机目标转速 (rpm)，按实际射频与减速比调整
#define TRIGGER_DIR             (-1.0f)     // 拨弹旋转方向（反向可改为 1.0f）

#define TRIGGER_PID_KP          18.0f
#define TRIGGER_PID_KI          0.3f
#define TRIGGER_PID_KD          0.0f
#define TRIGGER_PID_MAX_OUT     16000.0f    // M2006 限幅 10000（若为 M3508 可改为 16384）
#define TRIGGER_PID_MAX_IOUT    2500.0f

/* 长按 CH5 (rc.ch[4]) 状态机 */
#define FRIC_CH5_HOLD_THRES     300         // 触发长按的拨轮阈值
#define FRIC_CH5_RELEASE_THRES  50          // 判定松手的拨轮阈值
#define FRIC_CH5_HOLD_MS        500u        // 长按触发时长 (ms)

extern volatile bool b_FricStatus;
extern volatile bool b_TriggerStatus;
extern volatile fp32 f_FricTargetRPM;

#endif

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

/* 摩擦轮控制参数（CAN2 ID 1 & ID 2，对应 0x201 / 0x202） */
#define FRIC_TARGET_RPM         7000.0f     // 摩擦轮实战目标转速 (rpm，可按实际裁判弹速上限在 6000~9000 微调)
#define FRIC_RAMP_STEP_RPM      20.0f       // 软启动斜坡步进 (rpm / 1ms，约 0.35s 加速到 7000rpm)
#define FRIC_READY_DELAY_MS     400u        // 摩擦轮启动最短稳定计时 (ms)
#define FRIC_READY_SPEED_RATIO  0.85f       // 允许拨弹的双轮最低达速比例 (双轮实测 >= 85% 目标转速才置位 b_FricReady)
#define FRIC_STALL_DROP_RATIO   0.55f       // 射击途中任一摩擦轮跌破 55% 目标转速（如卡弹堵死），立即撤回 b_FricReady 停拨弹
#define FRIC_M1_DIR             (1.0f)      // ID 1 旋转方向（反向可改为 -1.0f）
#define FRIC_M2_DIR             (-1.0f)     // ID 2 旋转方向（与 ID 1 相反）

/* 正弦波跟踪测试参数：target = OFFSET + AMP * sin(2*PI*FREQ*t) */
#define FRIC_SIN_TEST_ENABLE    0           // 1: 启用正弦目标转速测试  0: 恢复固定转速
#define FRIC_SIN_OFFSET_RPM     5000.0f     // 正弦中心转速 (rpm)
#define FRIC_SIN_AMP_RPM        2000.0f     // 正弦幅值 (rpm)，范围 3000 ~ 8000 rpm
#define FRIC_SIN_FREQ_HZ        1.0f        // 正弦频率 (Hz)，0.5Hz = 周期 2 秒

#define FRIC_PID_KP             8.0f
#define FRIC_PID_KI             0.8f
#define FRIC_PID_KD             0.0f
#define FRIC_PID_MAX_OUT        16384.0f
#define FRIC_PID_MAX_IOUT       2000.0f

/* 长按 CH5 (rc.ch[4]) 状态机 */
#define FRIC_CH5_HOLD_THRES     300         // 触发长按的拨轮阈值
#define FRIC_CH5_RELEASE_THRES  50          // 判定松手的拨轮阈值
#define FRIC_CH5_HOLD_MS        500u        // 长按触发时长 (ms)

extern volatile bool b_FricStatus;
extern volatile bool b_FricReady;
extern volatile fp32 f_FricTargetRPM;

#endif

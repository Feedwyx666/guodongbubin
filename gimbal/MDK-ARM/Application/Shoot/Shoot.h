#ifndef __SHOOT_H
#define __SHOOT_H

#include "struct_typedef.h"
#include <stdbool.h>

/* 任务周期 (ms) */
#define SHOOT_TASK_PERIOD_MS    1u

/* 摩擦轮物理尺寸与弹速 <-> 转速换算参数 */
#define FRIC_WHEEL_DIAMETER_M   0.065f      // 摩擦轮直径 (m)，65 mm
#define FRIC_SLIP_EFFICIENCY    1.0f       // 弹丸加速效率/打滑系数 (0.80~0.90，用测速仪实测微调此系数即可对齐真实弹速)
#define FRIC_RPM_TO_MPS         ((3.14159265f * FRIC_WHEEL_DIAMETER_M / 60.0f) * FRIC_SLIP_EFFICIENCY)
#define FRIC_MPS_TO_RPM         (1.0f / FRIC_RPM_TO_MPS)

/* 摩擦轮控制参数（CAN2 ID 1 & ID 2，对应 0x201 / 0x202） */
#define FRIC_TARGET_SPEED_MPS   20.0f       // 目标出膛弹速 (m/s)，修改这里自动换算对应摩擦轮目标转速（17.5 m/s ≈ 6050 rpm）
#define FRIC_TARGET_RPM         (FRIC_TARGET_SPEED_MPS * FRIC_MPS_TO_RPM)
#define FRIC_RAMP_STEP_RPM      20.0f       // 软启动斜坡步进 (rpm / 1ms)
#define FRIC_READY_DELAY_MS     500u        // 摩擦轮启动满 0.5s 后置位 b_FricReady 通知底盘开始拨弹
#define FRIC_SPEED_CHECK_ENABLE 0           // 0: 仅按启动延时放行拨弹（关闭掉速切断）  1: 启用双轮在线与掉速联锁
#define FRIC_READY_SPEED_RATIO  0.85f       // (仅 FRIC_SPEED_CHECK_ENABLE=1 生效) 允许拨弹的双轮最低达速比例
#define FRIC_STALL_DROP_RATIO   0.55f       // (仅 FRIC_SPEED_CHECK_ENABLE=1 生效) 掉速切断比例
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

/* 蜂鸣器硬件故障报警总开关（1=开启 0=静音，开机校准提示音始终保留） */
#define BUZZER_FAULT_ALERT_ENABLE 1

extern volatile bool b_FricStatus;
extern volatile bool b_FricReady;
extern volatile fp32 f_FricTargetRPM;
extern volatile fp32 f_FricActualSpeedMps;

#endif

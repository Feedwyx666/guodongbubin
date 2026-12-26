#ifndef __DM_TASK_H
#define __DM_TASK_H

#include "struct_typedef.h"
#include "dm4310_drv.h"

#ifndef PI
#define PI 3.14159265f
#endif

/* 达妙电机抬升状态机 */
typedef enum
{
    DM_STATE_DISABLED = 0,   // 急停/失联失能态
    DM_STATE_SYNC_UPPER,     // 初始阶段：先将上关节 4310 缓慢同步到与下关节 4340 对应的水平角
    DM_STATE_DOWN,           // 下降位置：缓慢同步回到 0 位并保持水平
    DM_STATE_UP              // 抬升位置：缓慢同步抬升到 -PI/2 并保持水平（上电对齐后默认进入）
} dm_lift_state_e;

/* 控制周期与速度参数（MIT 模式） */
#define DM_CTRL_PERIOD_MS       5u              // 控制周期 5ms (200Hz)
#define DM_CTRL_DT              0.005f

#define DM_LIFT_POS_DOWN        (0.0f)          // 下降目标位（下关节 4340 编码器 0 位）
#define DM_LIFT_POS_UP          (-1.5707963f)   // 抬升目标位（下关节 4340 -PI/2）
#define DM_SYNC_VEL             1.20f           // 初始对齐阶段上关节角速度 (rad/s)
#define DM_LIFT_VEL             1.50f           // 同步折叠/抬升角速度 (rad/s，约 1.05s 走完 PI/2)

/* 软限位保护（按实际机械限位留余量，已为抬升态 ±20° Pitch 预留空间） */
#define DM_4340_POS_MIN         (-1.60f)
#define DM_4340_POS_MAX         (0.10f)
#define DM_4310_POS_MIN         (-0.25f)
#define DM_4310_POS_MAX         (1.95f)

/* MIT 刚度与阻尼参数 */
#define DM_4340_KP              20.0f
#define DM_4340_KD              2.0f
#define DM_4340_TFF             (-0.4f)         // 下关节重力补偿前馈

#define DM_4310_KP              10.0f
#define DM_4310_KD              1.0f
#define DM_4310_TFF             0.0f

#define DM_SYNC_ALIGN_ERR       0.08f           // 判定上关节已对齐到位的误差阈值 (rad)
#define DM_SYNC_TIMEOUT_MS      4000u           // 对齐阶段最大等待时间 (ms)

/* ch[4] 负方向长按切换升降参数（正方向 >300 用于摩擦轮，负方向 <-300 用于升降） */
#define DM_CH4_HOLD_THRES       (-300)          // 触发长按的拨轮阈值
#define DM_CH4_RELEASE_THRES    (-50)           // 判定松手的拨轮阈值
#define DM_CH4_HOLD_MS          300u            // 长按触发时长 (ms)

/* 右摇杆上下 (rc.ch[1]) 调整 Pitch 角度（仅最高处到位后可调 ±20°；折叠全程低头防干涉，到底回 0°） */
#define DM_PITCH_LIMIT_RAD      (0.3490659f)    // Pitch 限幅 ±20° (20 * PI / 180)
#define DM_PITCH_MAX_VEL        (0.60f)         // 满杆 Pitch 调整角速度 (rad/s，约 34°/s)
#define DM_PITCH_RESET_VEL      (1.20f)         // 折叠前低头/到底回正角速度 (rad/s)
#define DM_FOLD_PITCH_DOWN_RAD  (0.25f)         // 折叠过程中保持的朝下低头偏置 (rad，正值为朝下，抵消滞后防抬头撞限位)
#define DM_UP_ARRIVE_ERR        (0.08f)         // 判定已到达最高处的误差阈值 (rad，约 4.6°)
#define DM_DOWN_ARRIVE_POS      (-0.05f)        // 判定已降到底部的阈值 (rad)
#define DM_POS_SET_ARRIVE_ERR   (0.02f)         // 判定规划设定值已到达目标的阈值 (rad)
#define DM_PITCH_RC_DEADZONE    (20)            // 右摇杆死区
#define DM_PITCH_DIR            (-1.0f)         // 推杆方向

/* 云台 IMU 绝对 Pitch 自稳（确认云台 C 板安装矩阵与 Pitch 轴符号正确后可改为 1 启用） */
#define DM_PITCH_IMU_STAB_ENABLE 0
#define DM_PITCH_IMU_SIGN       (1.0f)          // 云台 IMU Pitch 与 4310 正方向符号匹配
#define DM_PITCH_IMU_KP         (0.6f)          // 绝对水平纠偏比例系数
#define DM_PITCH_IMU_MAX_CORR   (0.15f)         // 最大纠偏角限幅 (rad，约 ±8.6°)

extern motor_t dm_motor_4340, dm_motor_4310;
extern volatile dm_lift_state_e dm_lift_state;
extern volatile fp32 dm_pitch_offset;

#endif

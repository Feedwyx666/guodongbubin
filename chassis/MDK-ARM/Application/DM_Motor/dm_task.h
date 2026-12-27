#ifndef __DM_TASK_H
#define __DM_TASK_H

#include "struct_typedef.h"
#include "dm4310_drv.h"

#ifndef PI
#define PI 3.14159265f
#endif

/* 达妙电机抬升状态机（与云台板保持一致） */
typedef enum
{
    DM_STATE_DISABLED = 0,   // 急停/失联失能态
    DM_STATE_DAMPING_STOP,   // 急停过渡纯阻尼缓降态
    DM_STATE_SYNC_UPPER,     // 初始阶段：先将上关节 4310 缓慢同步到与下关节 4340 对应的水平角
    DM_STATE_DOWN,           // 下降位置：缓慢同步回到 0 位并保持水平
    DM_STATE_UP              // 抬升位置：缓慢同步抬升到 -PI/2 并保持水平
} dm_lift_state_e;

/* 控制周期与速度参数（MIT 模式） */
#define DM_CTRL_PERIOD_MS       5u              // 控制周期 5ms (200Hz)
#define DM_CTRL_DT              0.005f

#define DM_LIFT_POS_DOWN        (0.0f)          // 下降目标位（下关节 4340 编码器 0 位）
#define DM_LIFT_POS_UP          (-1.5707963f)   // 抬升目标位（下关节 4340 -PI/2）
#define DM_SYNC_VEL             1.20f           // 初始对齐阶段上关节角速度 (rad/s)
#define DM_LIFT_VEL             1.50f           // 同步折叠/抬升角速度 (rad/s)

/* 软限位保护 */
#define DM_4340_POS_MIN         (-1.60f)
#define DM_4340_POS_MAX         (0.10f)
#define DM_4310_POS_MIN         (-0.25f)
#define DM_4310_POS_MAX         (1.95f)

/* MIT 刚度与阻尼参数 */
#define DM_4340_KP              20.0f
#define DM_4340_KD              2.0f
#define DM_4340_TFF             (-0.4f)

#define DM_4310_KP              10.0f
#define DM_4310_KD              1.0f
#define DM_4310_TFF             0.0f

#define DM_SYNC_ALIGN_ERR       0.08f
#define DM_SYNC_TIMEOUT_MS      4000u

#define DM_CH4_HOLD_THRES       (-300)
#define DM_CH4_RELEASE_THRES    (-50)
#define DM_CH4_HOLD_MS          300u

#define DM_PITCH_LIMIT_RAD      (0.3490659f)
#define DM_PITCH_MAX_VEL        (0.60f)
#define DM_PITCH_RESET_VEL      (1.20f)
#define DM_FOLD_PITCH_DOWN_RAD  (0.25f)
#define DM_UP_ARRIVE_ERR        (0.08f)
#define DM_DOWN_ARRIVE_POS      (-0.05f)
#define DM_POS_SET_ARRIVE_ERR   (0.02f)
#define DM_PITCH_RC_DEADZONE    (20)
#define DM_PITCH_DIR            (-1.0f)

extern motor_t dm_motor_4340, dm_motor_4310;
extern volatile dm_lift_state_e dm_lift_state;
extern volatile fp32 dm_pitch_offset;

#endif

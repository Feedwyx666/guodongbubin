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
    DM_STATE_DISABLED = 0,   // 急停/失联失能态（等待遥控就绪 + 云台 IMU 零偏校准完成 + 双电机在线）
    DM_STATE_DAMPING_STOP,   // 急停过渡纯阻尼缓降态（KP=0, KD>0 粘滞制动防高位自由落体砸击）
    DM_STATE_SYNC_UPPER,     // 初始阶段：先将上关节 4310 缓慢同步到与下关节 4340 对应的水平角
    DM_STATE_DOWN,           // 下降位置：缓慢同步回到 0 位并保持水平
    DM_STATE_UP              // 抬升位置：缓慢同步抬升到 -PI/2 并保持水平（上电对齐后默认进入）
} dm_lift_state_e;

/* 控制周期与速度参数（MIT 模式） */
#define DM_CTRL_PERIOD_MS       5u              // 控制周期 5ms (200Hz)
#define DM_CTRL_DT              0.005f

/* 单电机独立 MIT 量程配置（须与达妙上位机写入各电机 Flash 的 PMAX/VMAX/TMAX 完全一致） */
#define DM_4310_P_MAX           12.5f
#define DM_4310_V_MAX           30.0f
#define DM_4310_T_MAX           10.0f
#define DM_4310_KP_MAX          500.0f
#define DM_4310_KD_MAX          5.0f

/* 注：当前实车 4340 上位机参数与 4310 同为 12.5/30/10；若在达妙上位机将 4340 扭矩量程改为 28N·m，只需修改 DM_4340_T_MAX */
#define DM_4340_P_MAX           12.5f
#define DM_4340_V_MAX           30.0f
#define DM_4340_T_MAX           10.0f
#define DM_4340_KP_MAX          500.0f
#define DM_4340_KD_MAX          5.0f

/* 在线检测与急停缓降保护参数 */
#define DM_OFFLINE_TIMEOUT_MS   150u            // 达妙 CAN 反馈离线判定超时 (ms)
#define DM_SAFE_DAMP_MS         600u            // 急停/断联时纯阻尼粘滞缓降持续时间 (ms)
#define DM_4340_SAFE_DAMP_KD    3.5f            // 急停缓降阶段下关节 4340 粘滞阻尼系数
#define DM_4310_SAFE_DAMP_KD    2.0f            // 急停缓降阶段上关节 4310 粘滞阻尼系数

#define DM_LIFT_POS_DOWN        (0.0f)          // 下降目标位（下关节 4340 编码器 0 位，水平折叠）
#define DM_LIFT_POS_UP          (-1.5707963f)   // 抬升目标位（下关节 4340 -PI/2，竖直抬升）
#define DM_SYNC_VEL             1.20f           // 初始对齐阶段上关节角速度 (rad/s)
#define DM_LIFT_VEL             1.50f           // 同步折叠/抬升角速度 (rad/s，约 1.05s 走完 PI/2)

/* 软限位保护（按实际机械限位留余量，已为抬升态 ±20° Pitch 预留空间） */
#define DM_4340_POS_MIN         (-1.60f)
#define DM_4340_POS_MAX         (0.10f)
#define DM_4310_POS_MIN         (-0.25f)
#define DM_4310_POS_MAX         (1.95f)

/* MIT 刚度、阻尼与余弦重力补偿基准参数 */
#define DM_4340_KP              20.0f
#define DM_4340_KD              2.0f
#define DM_4340_TFF             (-0.4f)         // 下关节水平位 (q1=0) 最大重力补偿力矩，随 cos(q1) 自动衰减至竖直位 0

#define DM_4310_KP              10.0f
#define DM_4310_KD              1.0f
#define DM_4310_TFF             0.0f            // 上关节水平位最大重力偏心力矩，随 cos(q1+q2) 自动补偿

#define DM_VEL_FF_LPF_ALPHA     0.35f           // 下关节反馈角速度一阶低通系数（滤除 12-bit 量化毛刺防上关节抖动）

#define DM_SYNC_ALIGN_ERR       0.08f           // 判定上关节已对齐到位的误差阈值 (rad)
#define DM_SYNC_MAX_ALLOW_ERR   0.20f           // 超时放行允许的最大残余误差 (rad)，过大说明机械受阻禁止强行抬升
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

/* 云台 IMU 绝对 Pitch 闭环积分自稳（确认云台 C 板安装矩阵与 Pitch 轴符号正确后可改为 1 启用） */
#define DM_PITCH_IMU_STAB_ENABLE 0
#define DM_PITCH_IMU_SIGN       (1.0f)          // 云台 IMU Pitch 与 4310 正方向符号匹配
#define DM_PITCH_IMU_KI         (2.5f)          // 绝对水平积分纠偏增益 (1/s)，消除原纯比例代数环 62.5% 稳态坡度残差
#define DM_PITCH_IMU_DEADZONE   (0.005f)        // 姿态纠偏死区 (rad，约 0.29°)
#define DM_PITCH_IMU_MAX_CORR   (0.15f)         // 最大纠偏角限幅 (rad，约 ±8.6°)

/* 视觉自瞄 Pitch 接管参数（仅 DM_STATE_UP 到顶且右拨杆 s[0]==UP 且视觉 control==1 时生效） */
#define DM_VISION_PITCH_SIGN    (-1.0f)         // 视觉下发 pitch 符号映射（与 071-Aimbot-test 一致，若实车反向改为 1.0f）
#define DM_VISION_PITCH_MAX_VEL (2.50f)         // 视觉接管时 Pitch 最大跟踪角速度 (rad/s，防跳变猛抽)

extern motor_t dm_motor_4340, dm_motor_4310;
extern volatile dm_lift_state_e dm_lift_state;
extern volatile fp32 dm_pitch_offset;
extern volatile uint8_t g_dm_disable_mask;

#endif

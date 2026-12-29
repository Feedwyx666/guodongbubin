# 果冻步兵 (`guodongbubin`) 双 C 板控制框架与全参数手册

> 更新时间：2026-12-27 ｜ 架构：**单仓库双 C 板（云台 `gimbal/` + 底盘 `chassis/`）**，所有可调参数已集中整理至各模块 `.h` 头文件。详细缺陷修复清单见 [FIX_REPORT.md](FIX_REPORT.md)。

---

## 一、双 C 板总架构与 CAN 通信拓扑

- **DR16 遥控接收机**：接入 **底盘 C 板 `USART3 (DBUS)`**（双缓冲解析 + 全通道合法性校验，零延迟直控底盘/Yaw/拨弹，经 `0x303` 转发云台）。
- **底盘 CAN1**：4×底盘 M3508 (`0x200` / `0x201~0x204`) + **Yaw GM6020 (`0x1FE` / `0x205`)** + 拨弹 M3508 (`0x1FF[2..3]` / `0x206`)。
- **底盘 CAN2 ↔ 云台 CAN1 ↔ 视觉 NUC (USB-to-CAN)**：过滑环双板通信与自瞄视觉共用干线（1 Mbps，零 ID 冲突）：
  - `0x301`（**1 kHz**，云台 `INS_task` → 底盘）：`float gimbal_yaw (rad)` + `float gimbal_world_gyro_z (rad/s)`
  - `0x302`（**200 Hz**，云台 `Gimbal_Task` → 底盘）：云台 `flags (safe_stop / imu_ready / fric_ready / dm_folded)` + `seq`
  - `0x303`（**200 Hz**，底盘 `Gimbal_Task` → 云台）：底盘本地 DR16 转发 `int16 ch1, ch4` + `flags (safe_stop / s0 / s1)` + `seq`
  - `0x0FF`（**NUC → 双板同步直收**）：`sp_vision_25` 下发 `control, shoot, yaw×1e4, pitch×1e4, dist×1e4`（`200 ms` 离线自动退出）
  - `0x100`（**500 Hz**，云台 `INS_task` → NUC）：上报云台四元数 `[x, y, z, w] × 1e4`
  - `0x101`（**40 Hz**，云台 `Gimbal_Task` → NUC）：上报弹速与自瞄开关状态（`s[0]=UP` 为 `auto_aim`）
- **正交拨杆逻辑**：右拨杆 `s[0]` 控制 **下=下电急停 / 中=手动 / 上=开启自瞄**；左拨杆 `s[1]` 控制 **上=无头+小陀螺 / 中=无头 / 下=底盘跟随**。
- **云台 CAN2**：2×摩擦轮 (`0x200` / `0x201~0x202`) + 达妙上关节 4310 (`0x001` / `0x11`) + 下关节 4340 (`0x002` / `0x12`)。

---

## 二、重点解析：围绕 Yaw GM6020 的控制框架与补偿/前馈设计

GM6020 通过 **1:1 同步带** 驱动装有两颗达妙和摩擦轮的大惯量云台。本工程围绕 Yaw 6020 构建了 **云台惯导世界系直测闭环 + 细调抗饱和积分 + 零滞后开环摩擦前馈 + 反馈低通/总输出陷波解耦滤波 + 折叠态惯量调度 + 六重安全联锁** 的完整链路：

### 2.1 控制框图

```mermaid
flowchart LR
    subgraph UP["云台 C 板 (1kHz)"]
        U_IMU["云台 BMI088 + AHRS (40°C 恒温)<br/>静止门控零漂校准 + 四元数世界系投影"]
        U_RC["DR16 接收机"]
        U_IMU -->|"0x301 (1kHz 事件直发)"| BUS["云台 CAN1 <-> 底盘 CAN2"]
        U_RC -->|"0x302 (200Hz)"| BUS
    end

    subgraph DOWN["底盘 C 板 — Gimbal_Task (1kHz osDelayUntil)"]
        BUS --> RX["get_gimbal_board_rx_snapshot<br/>(50ms/100ms 断联与 seq 冻结检测)"]
        RX -->|"ch0"| Expo["无缝死区(±5) + 立方曲线(0.6) + LPF(15ms)"]
        Expo -->|"omega_cmd"| Int["世界系目标角积分 + ±0.2 rad 超前限幅"]
        Expo -->|"1.0 × omega_cmd"| RCFF["摇杆速度前馈"]
        Int -->|"yaw_angle_set"| Err["rad_format 过零误差 + ±0.003 无缝死区"]
        RX -->|"- gimbal_yaw"| Err
        Err --> PosPID["位置环 P(150) + 细调I(0.12, ±15rpm)<br/>- 直接世界系陀螺速率阻尼 D(0.5)"]
        PosPID -->|"pos_out"| SumSpd["speed_set (rpm)"]
        RCFF --> SumSpd
        SumSpd --> SpdPID["速度环 P (Kp=320, 折叠态×0.85)"]
        RX -->|"- world_gyro_z (rpm)"| SpdPID
        SpdPID --> LPF["18Hz 二阶巴特沃斯低通 (仅滤反馈)"]
        D_Gyro["底盘 INS_gyro2"] -->|"滤波 α=0.6 + ±0.05 无缝死区"| FricFF["零滞后库仑动摩擦力前馈<br/>±2500 (±3 rpm 窄过渡带)"]
        LPF --> SumCur["pre_notch_cur"]
        FricFF --> SumCur
        SumCur --> Notch["35Hz 二阶陷波器 (Q=1.5)"]
        Notch --> Out["±16000 × YAW_ECD_DIR_SIGN -> 0x1FE"]
        ECD["6020 编码器 0x205"] -->|"yaw_relatively_angle"| CH["供底盘正交旋转无头模式 / 底盘跟随"]
    end
```

### 2.2 围绕 Yaw 6020 的 11 项核心工程机制
| 机制 | 解决的痛点 | 实现位置 |
| :--- | :--- | :--- |
| **1. GM6020 内部电流环 (`0x1FE`)** | 替代 `0x1FF` 电压模式，消除电池压降和反电动势对力矩线性的影响 | [CAN_receive.h](chassis/MDK-ARM/Application/Can/CAN_receive.h) |
| **2. 云台 IMU 世界系 Yaw 与四元数投影 `world_gyro_z`** | 绕过同步带偏心/齿隙与 6020 速度量化噪声，并消除达妙抬头/低头时陀螺仪轴向投影误差 | [INS_task.c](gimbal/MDK-ARM/Application/INS/INS_task.c) / [Gimbal_Task.c](chassis/MDK-ARM/Application/Gimbal/Gimbal_Task.c) |
| **3. 6020 编码器与三向极性完全解耦** | 编码器仅算 `yaw_relatively_angle`；电机、云台 IMU、底盘 IMU 方向宏互不耦合 | [Gimbal_Task.h](chassis/MDK-ARM/Application/Gimbal/Gimbal_Task.h) |
| **4. 摇杆无缝死区 + 立方曲线 + 一阶低通 + 无感切模式** | 小杆量细腻、大杆量迅速；活跃底盘模式间切换不重置目标超前角 | [Gimbal_Task.c](chassis/MDK-ARM/Application/Gimbal/Gimbal_Task.c) |
| **5. 目标超前角限幅 (`LEAD_LIMIT = ±0.2 rad`)** | 防止云台受阻时目标角越积越远导致松手猛甩或跨 ±π 反转 | [Gimbal_Task.c](chassis/MDK-ARM/Application/Gimbal/Gimbal_Task.c) |
| **6. 细调区抗饱和积分 (`KI=0.12, MAX_IOUT=15 rpm`)** | 仅在松手且 `<0.08 rad` 内积分破除静摩擦，消除原纯 PD `~3.15°` 稳态静差，大角度转向自动泄放零超调 | [Gimbal_Task.c](chassis/MDK-ARM/Application/Gimbal/Gimbal_Task.c) |
| **7. 直接世界系陀螺速率阻尼 (`KD=0.5 rpm/(rad/s)`)** | 替代离散角度误差差分，无推杆阶跃微分冲击、无死区边界毛刺 | [Gimbal_Task.c](chassis/MDK-ARM/Application/Gimbal/Gimbal_Task.c) |
| **8. 底盘陀螺仪无缝死区 + 零滞后动摩擦力前馈 (`±2500`)** | 旁路 18 Hz 低通消除 `~12 ms` 滞后，小陀螺旋转瞬间提前抵消滑环/同步带摩擦阻力 | [Gimbal_Task.c](chassis/MDK-ARM/Application/Gimbal/Gimbal_Task.c) |
| **9. 反馈 18 Hz 低通 + 总输出 35 Hz 陷波器** | 反馈高频噪声衰减 4~8 倍，同时挖掉反馈与前馈中的同步带 28~44 Hz 扭转共振能量 | [Gimbal_Task.c](chassis/MDK-ARM/Application/Gimbal/Gimbal_Task.c) |
| **10. 达妙折叠态惯量增益调度 (`0.85x`)** | 折叠/升降过渡期大转动惯量下自动下调反馈刚度，防止谐振频点下移引发抖动 | [Gimbal_Task.c](chassis/MDK-ARM/Application/Gimbal/Gimbal_Task.c) |
| **11. 六重安全兜底** | 下电 / `board_rc_is_lost(100ms)` / `board_imu_is_lost(50ms)` / `safe_stop` / 云台或底盘 `!imu_ready` 任一触发即清状态并发 `0` 电流 | [Gimbal_Task.c](chassis/MDK-ARM/Application/Gimbal/Gimbal_Task.c) |

### 2.3 Yaw 6020 参数全表（[Gimbal_Task.h](chassis/MDK-ARM/Application/Gimbal/Gimbal_Task.h)）
| 参数名 | 当前值 | 含义与调参说明 |
| :--- | :--- | :--- |
| `GIMBAL_YAW_SPEED_KP / KI / KD` | `320.0f` / `0.0f` / `0.0f` | 内环速度比例（决定总刚度；有啸叫先降 KP）；稳态静差交由外环细调抗饱和积分消除 |
| `GIMBAL_YAW_SPEED_MAX_OUT / MAX_IOUT` | `16000.0f` / `2500.0f` | 6020 电流模式输出上限（满量程 16384 = 3 A）与积分限幅 |
| `GIMBAL_YAW_POSITION_KP / KI / KD` | `150.0f` / `0.12f` / `0.5f` | 外环角度 P + 细调区积分 KI + 直接世界系陀螺速率阻尼 KD (`rpm / (rad/s)`) |
| `GIMBAL_YAW_POSITION_MAX_OUT / MAX_IOUT` | `300.0f` / `15.0f` rpm | 外环最大纠偏转速与细调区最大破静摩擦积分转速 |
| `YAW_FRONT_ECD` / `YAW_ECD_DIR_SIGN` | `194` / `1.0f` | 车头正前方 6020 编码器零点与 6020 电机物理安装方向符号 |
| `GIMBAL_IMU_YAW_SIGN` / `CHASSIS_IMU_YAW_SIGN` | `1.0f` / `1.0f` | 云台 IMU 与底盘 IMU 世界系逆时针正方向符号 |
| `RC_DEADZONE` / `YAW_EXPO_ALPHA` / `YAW_MAX_OMEGA` / `YAW_LPF_TAU` | `5.0f` / `0.6f` / `10.0f` / `0.015f` | 右摇杆无缝死区、立方曲线权重、满杆角速度(rad/s)与低通时间常数(s) |
| `LEAD_LIMIT` / `GIMBAL_YAW_POS_DEADZONE` / `GIMBAL_YAW_POS_ISEP_ERR` | `0.2f` / `0.003f` / `0.08f` rad | 超前限幅、位置无缝死区、细调积分分离窗口 |
| `GIMBAL_YAW_FRIC_FF_CUR` / `RAMP_RPM` / `FOLD_GAIN_SCALE` | `2500.0f` / `3.0f` rpm / `0.85f` | 开环动摩擦力前馈幅值、窄过渡带与达妙折叠态增益缩放系数 |
| `GIMBAL_YAW_NOTCH_*` / `GIMBAL_YAW_LPF_*` | `35Hz Q=1.5` / `18Hz Q=0.7071` | 1 kHz 严格周期采样下的二阶陷波器与二阶巴特沃斯低通系数 |

---

## 三、其余模块参数速查

### 1. 底盘与底盘跟随（底盘 [Motor.h](chassis/MDK-ARM/Application/FricMotor/Motor.h)）
- 麦轮与防饱和常量：`CHASSIS_WZ_R = 0.5f`、`CHASSIS_SPEED_K = 15.0f`、`CHASSIS_SPIN_WZ = 500`、`CHASSIS_WHEEL_MAX_RPM = 8500.0f`（四轮等比例防饱和）、`CHASSIS_TOTAL_CURRENT_LIMIT = 40000.0f`。
- 4×3508 速度环：`SHOOT_MOTOR_PID_KP = 7.5f`、`KI = 0.15f`、`KD = 1.5f`、`MAX_OUT = 16384.0f`。
- 左拨杆在下底盘跟随 (`CHASSIS_RECENTER`)：`CHASSIS_FOLLOW_PID_KP = 450.0f`、`KD = 12.0f`（测量值低通微分）、`MAX_OUT = 600.0f`、`MAX_IOUT = 45.0f`、`DEADZONE = 0.02f` rad。

### 2. 发射机构（云台摩擦轮 + 底盘拨弹）
- **云台 C 板 ([gimbal/Shoot.h](gimbal/MDK-ARM/Application/Shoot/Shoot.h))**：双摩擦轮 `FRIC_TARGET_RPM = 1000.0f`、`FRIC_RAMP_STEP_RPM = 20.0f/ms`、`FRIC_PID_KP = 8.0f, KI = 0.8f`，长按 CH5 满 `500 ms` 启动（支持滑行热重启转速衔接）；默认运转满 `FRIC_READY_DELAY_MS = 500 ms` 置位 `b_FricReady` 经 `0x302` 通知底盘（预留 `FRIC_SPEED_CHECK_ENABLE` 掉速切断开关，默认关闭 `0`）。
- **底盘 C 板 ([chassis/Shoot.h](chassis/MDK-ARM/Application/Shoot/Shoot.h))**：收到 `up_snap.fric_ready == 1` 且拨弹电机在线时启动 CAN1 ID 6 拨弹 M3508（`1200 rpm ≈ 15.22 发/秒`）；低速 `<150 rpm` 且电流 `>8000` 持续 `250 ms` 自动以 `-1500 rpm` 反转 `200 ms` 退弹，连续 3 次失败进 `LOCKED` 停转保护。

### 3. 达妙双关节折叠与 Pitch（云台 [gimbal/dm_task.h](gimbal/MDK-ARM/Application/DM_Motor/dm_task.h)）
- 状态机：`DISABLED`（等待非急停 + 云台 IMU 零偏校准完成 + 双电机在线）→ `SYNC_UPPER` (`1.20 rad/s` 对齐水平) → `UP` (`-π/2`, 默认) ↔ `DOWN` (`0`, 左拨轮负向长按 300 ms 切换，`DM_LIFT_VEL = 1.50 rad/s`)；急停/断联先经 `DAMPING_STOP`（`600 ms` 纯粘滞阻尼缓降）再转入 `DISABLED`。
- 动力学与保护：独立配置 `DM_4310_*` / `DM_4340_*` MIT 量程；二连杆余弦重力补偿；下关节反馈角速度低通前馈 (`α=0.35`)；运行态掉线/报故障/丢使能帧自动恢复；折叠全程保持 `+0.25 rad` 朝下偏置防干涉，最高处到位后解锁右摇杆 **±20°** Pitch（及 `DM_PITCH_IMU_STAB_ENABLE` 闭环积分水平自稳）。

### 4. 底盘 VOFA+ 10 通道同拍遥测映射（`USART6 921600 bps, JustFloat`）
| 通道 | 内容 | 通道 | 内容 |
| :--- | :--- | :--- | :--- |
| `tx[0]` | Yaw 世界系目标转速 (rpm) | `tx[5]` | 拨弹 3508 输出电流 |
| `tx[1]` | Yaw 云台世界系实际转速 `world_gyro_z` (rpm) | `tx[6]` | 云台绝对航向角 `gimbal_yaw` (deg) |
| `tx[2]` | Yaw 位置环输出 `pos_out` (rpm) | `tx[7]` | 6020 相对角 `yaw_rel` (deg) |
| `tx[3]` | 拨弹 3508 目标转速 (rpm) | `tx[8]` | 底盘陀螺仪 `INS_gyro[2]` (rpm) |
| `tx[4]` | 拨弹 3508 实际转速 (rpm) | `tx[9]` | 双板状态码 (`imu_ready*10 + fric_ready`) |

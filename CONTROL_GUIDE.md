# 果冻步兵 (`guodongbubin`) 双 C 板控制框架与全参数手册

> 更新时间：2026-12-27 ｜ 架构：**单仓库双 C 板（云台 `gimbal/` + 底盘 `chassis/`）**，所有可调参数已集中整理至各模块 `.h` 头文件。

---

## 一、双 C 板总架构与 CAN 通信拓扑

- **DR16 遥控接收机**：接入 **云台 C 板 `USART3 (DBUS)`**。
- **底盘 CAN1**：4×底盘 M3508 (`0x200` / `0x201~0x204`) + **Yaw GM6020 (`0x1FE` / `0x205`)** + 拨弹 M3508 (`0x1FF[2..3]` / `0x206`)。
- **底盘 CAN2 ↔ 云台 CAN1**：过滑环专职双板通信干线（1 Mbps，无电机干扰），云台单向高速下发：
  - `0x301`（**1 kHz**）：`float gimbal_yaw (rad)` + `float gimbal_gyro_z (rad/s)`
  - `0x302`（**200 Hz**）：`int16 ch0, ch2, ch3` + `flags (safe_stop / s0 / s1 / imu_ready / fric_ready)` + `seq` 心跳
- **云台 CAN2**：2×摩擦轮 (`0x200` / `0x201~0x202`) + 达妙上关节 4310 (`0x001` / `0x11`) + 下关节 4340 (`0x002` / `0x12`)。

---

## 二、重点解析：围绕 Yaw GM6020 的控制框架与补偿/前馈设计

GM6020 通过 **1:1 同步带** 驱动装有两颗达妙和摩擦轮的大惯量云台。相比传统“单板编码器+纯 PID”方案，本工程围绕 Yaw 6020 构建了 **云台惯导直测闭环 + 开环摩擦前馈 + 双级抗谐振滤波 + 多重安全联锁** 的完整链路：

### 2.1 控制框图

```mermaid
flowchart LR
    subgraph UP["云台 C 板 (1kHz)"]
        U_IMU["云台 BMI088 + AHRS<br/>开机 1.5s 静止零漂校准"]
        U_RC["DR16 接收机"]
        U_IMU -->|"0x301 (1kHz)"| BUS["云台 CAN1 <-> 底盘 CAN2"]
        U_RC -->|"0x302 (200Hz)"| BUS
    end

    subgraph DOWN["底盘 C 板 — Gimbal_Task (1kHz)"]
        BUS --> RX["gimbal_board_rx<br/>(50ms/100ms 断联检测)"]
        RX -->|"ch0"| Expo["无缝死区(±5) + 立方曲线(0.6) + LPF(15ms)"]
        Expo -->|"omega_cmd"| Int["世界系目标角积分 + ±0.2 rad 超前限幅"]
        Expo -->|"1.0 × omega_cmd"| RCFF["摇杆速度前馈"]
        Int -->|"yaw_angle_set"| Err["rad_format 过零误差 + ±0.003 无缝死区"]
        RX -->|"- gimbal_yaw"| Err
        Err --> PosPID["位置环 PD (Kp=150, Kd=4.0, 积分分离)"]
        PosPID -->|"pos_out"| SumSpd["speed_set (rpm)"]
        RCFF --> SumSpd
        SumSpd --> SpdPID["速度环 P (Kp=320, Ki=0)"]
        RX -->|"- gimbal_gyro_z (rpm)"| SpdPID
        D_Gyro["底盘 INS_gyro2"] -->|"滤波 α=0.6 + ±0.05 死区"| FricFF["纯开环库仑动摩擦力前馈<br/>±2500 (±3 rpm 窄过渡带)"]
        SpdPID --> SumCur["raw_cur"]
        FricFF --> SumCur
        SumCur --> Notch["35Hz 二阶陷波器 (Q=1.5)"]
        Notch --> LPF["18Hz 二阶巴特沃斯低通 (Q=0.7071)"]
        LPF --> Out["±16000 限幅 -> CAN1 0x1FE (GM6020 电流模式)"]
        ECD["6020 编码器 0x205"] -->|"yaw_relatively_angle"| CH["供底盘无头模式 / 底盘跟随"]
    end
```

### 2.2 围绕 Yaw 6020 新增的 10 项核心工程机制
| 机制 | 解决的痛点 | 实现位置 |
| :--- | :--- | :--- |
| **1. GM6020 内部电流环 (`0x1FE`)** | 替代 `0x1FF` 电压模式，消除电池压降和反电动势对力矩线性的影响 | [CAN_receive.h](chassis/MDK-ARM/Application/Can/CAN_receive.h#L45) |
| **2. 云台 IMU 直测世界系 Yaw 与 `gyro_z`** | 彻底绕过 1:1 同步带偏心/弹性/齿隙、6020 整数 `1 rpm` 台阶噪声以及底盘向心加速度干扰，实现小陀螺绝对自稳 | [Gimbal_Task.c](chassis/MDK-ARM/Application/Gimbal/Gimbal_Task.c#L164-L270) |
| **3. 6020 编码器职责解耦** | 编码器 `ecd` 仅计算 `yaw_relatively_angle` 给底盘无头解算和底盘跟随，不污染云台闭环 | [Gimbal_Task.c](chassis/MDK-ARM/Application/Gimbal/Gimbal_Task.c#L168-L170) |
| **4. 摇杆无缝死区 + 立方曲线 + 一阶低通 + 截尾归零** | 小杆量细腻、大杆量快速、过死区无阶跃、松手无浮点残余漂移 | [Gimbal_Task.c](chassis/MDK-ARM/Application/Gimbal/Gimbal_Task.c#L118-L148) |
| **5. 目标超前角限幅 (`LEAD_LIMIT = ±0.2 rad`)** | 防止云台受阻时目标角越积越远导致松手猛甩或跨 ±π 反转 | [Gimbal_Task.c](chassis/MDK-ARM/Application/Gimbal/Gimbal_Task.c#L194-L199) |
| **6. 过零归一化 + 无缝微死区 (`±0.003 rad`) + 积分分离** | 跨 ±180° 走最短路径；消除静止微抖；杜绝积分饱和倒转 | [Gimbal_Task.c](chassis/MDK-ARM/Application/Gimbal/Gimbal_Task.c#L223-L237) |
| **7. 位置环 PD 抗超调 (`KP=150, KD=4.0`)** | 适配双板云台 IMU 闭环，消除左右调 Yaw 松手超调回摆 | [Gimbal_Task.h](chassis/MDK-ARM/Application/Gimbal/Gimbal_Task.h#L34-L36) |
| **8. 底盘陀螺仪纯开环动摩擦力前馈 (`±2500`, `±3 rpm`)** | 慢推摇杆立刻破除静摩擦消“一格一格”粘滑；小陀螺旋转时提前抵消同步带/滑环阻力且不引入闭环高频增益 | [Gimbal_Task.c](chassis/MDK-ARM/Application/Gimbal/Gimbal_Task.c#L254-L265) |
| **9. 35 Hz 陷波器 + 18 Hz 二阶巴特沃斯低通** | 挖掉同步带 28~44 Hz 扭转共振峰并在 35~50 Hz 衰减 4~8 倍，0~3 Hz 满刚度低滞后，让 `SPEED_KP = 320` 完全静音 | [Gimbal_Task.c](chassis/MDK-ARM/Application/Gimbal/Gimbal_Task.c#L267-L300) |
| **10. 五重安全兜底** | 下电 / `board_rc_is_lost(100ms)` / `board_imu_is_lost(50ms)` / `safe_stop` / `!imu_ready` 任一触发即清全部 PID 与滤波器状态并发 `0` 电流 | [Gimbal_Task.c](chassis/MDK-ARM/Application/Gimbal/Gimbal_Task.c#L54-L64) |

### 2.3 Yaw 6020 参数全表（[Gimbal_Task.h](chassis/MDK-ARM/Application/Gimbal/Gimbal_Task.h)）
| 参数名 | 当前值 | 含义与调参说明 |
| :--- | :--- | :--- |
| `GIMBAL_YAW_SPEED_KP / KI / KD` | `320.0f` / `0.0f` / `0.0f` | 内环速度比例（决定总刚度；有啸叫先降 KP）；去 KI 消急停超调 |
| `GIMBAL_YAW_SPEED_MAX_OUT / MAX_IOUT` | `16000.0f` / `2500.0f` | 6020 电流模式输出上限（满量程 16384 = 3 A）与积分限幅 |
| `GIMBAL_YAW_POSITION_KP / KI / KD` | `150.0f` / `0.0f` / `4.0f` | 外环世界系角度 PD；`KD=4.0` 利用云台 IMU 平滑角度提供干脆刹车阻尼 |
| `GIMBAL_YAW_POSITION_MAX_OUT` | `300.0f` rpm | 外环最大纠偏目标转速 |
| `YAW_FRONT_ECD` / `YAW_ECD_DIR_SIGN` | `194` / `1.0f` | 车头正前方 6020 编码器零点与编码器方向符号 |
| `GIMBAL_IMU_YAW_SIGN` | `1.0f` | 云台 IMU Yaw 方向符号（若闭环反向跑飞改为 `-1.0f`） |
| `RC_DEADZONE` / `YAW_EXPO_ALPHA` / `YAW_MAX_OMEGA` / `YAW_LPF_TAU` | `5.0f` / `0.6f` / `10.0f` / `0.015f` | 右摇杆无缝死区、立方曲线权重、满杆角速度(rad/s)与低通时间常数(s) |
| `LEAD_LIMIT` / `GIMBAL_YAW_POS_DEADZONE` / `GIMBAL_YAW_POS_ISEP_ERR` | `0.2f` / `0.003f` / `0.08f` rad | 超前限幅、位置无缝死区、积分分离阈值 |
| `GIMBAL_YAW_FRIC_FF_CUR` / `RAMP_RPM` | `2500.0f` / `3.0f` rpm | 纯开环动摩擦力前馈电流幅值与窄线性过渡带 |
| `GIMBAL_YAW_NOTCH_*` / `GIMBAL_YAW_LPF_*` | `35Hz Q=1.5` / `18Hz Q=0.7071` | 1 kHz 采样下的二阶陷波器与二阶巴特沃斯低通系数 |

---

## 三、其余模块参数速查

### 1. 底盘与底盘跟随（底盘 [Motor.h](chassis/MDK-ARM/Application/FricMotor/Motor.h)）
- 麦轮常量：`CHASSIS_WZ_R = 0.5f`、`CHASSIS_SPEED_K = 15.0f`、`CHASSIS_SPIN_WZ = 500`。
- 4×3508 速度环：`SHOOT_MOTOR_PID_KP = 7.5f`、`KI = 0.15f`、`KD = 1.5f`、`MAX_OUT = 16384.0f`。
- 左拨杆在下底盘跟随 (`CHASSIS_RECENTER`)：`CHASSIS_FOLLOW_PID_KP = 450.0f`、`KD = 12.0f`、`MAX_OUT = 600.0f`、`DEADZONE = 0.02f` rad。

### 2. 发射机构（云台摩擦轮 + 底盘拨弹）
- **云台 C 板 ([gimbal/Shoot.h](gimbal/MDK-ARM/Application/Shoot/Shoot.h))**：双摩擦轮 `FRIC_TARGET_RPM = 9000.0f`、`FRIC_RAMP_STEP_RPM = 20.0f/ms`、`FRIC_PID_KP = 8.0f, KI = 0.8f`，长按 CH5 满 `500 ms` 启动，运转满 `FRIC_READY_DELAY_MS = 500 ms` 后置位 `b_FricReady` 经 `0x302` 通知底盘。
- **底盘 C 板 ([chassis/Shoot.h](chassis/MDK-ARM/Application/Shoot/Shoot.h))**：收到 `up->fric_ready == 1` 后启动 CAN1 ID 6 拨弹 M3508（`1200 rpm ≈ 15.22 发/秒`，`KP=8.0, KI=0.3, MAX_OUT=16000`）；低速 `<150 rpm` 且电流 `>8000` 持续 `250 ms` 自动以 `-1500 rpm` 反转 `200 ms` 退弹，连续 3 次失败进 `LOCKED` 停转保护。

### 3. 达妙双关节折叠与 Pitch（云台 [gimbal/dm_task.h](gimbal/MDK-ARM/Application/DM_Motor/dm_task.h)）
- 状态机：`DISABLED` → `SYNC_UPPER` (`1.20 rad/s` 对齐水平) → `UP` (`-π/2`, 默认) ↔ `DOWN` (`0`, 左拨轮负向长按 300 ms 切换，`DM_LIFT_VEL = 1.50 rad/s`)。
- 防干涉：折叠前抬头先低头、全程保持 `DM_FOLD_PITCH_DOWN_RAD = +0.25 rad` 朝下偏置、到底平滑回 `0°`；仅最高处到位后解锁右摇杆 **±20°** Pitch（预留 `DM_PITCH_IMU_STAB_ENABLE` 云台 IMU 绝对水平自稳开关）。

### 4. 底盘 VOFA+ 10 通道遥测映射（`USART6 921600 bps, JustFloat`）
| 通道 | 内容 | 通道 | 内容 |
| :--- | :--- | :--- | :--- |
| `tx[0]` | Yaw 世界系目标转速 (rpm) | `tx[5]` | 拨弹 3508 输出电流 |
| `tx[1]` | Yaw 云台 IMU 实际转速 `gimbal_gyro_z` (rpm) | `tx[6]` | 云台绝对航向角 `gimbal_yaw` (deg) |
| `tx[2]` | Yaw 位置环输出 `pos_out` (rpm) | `tx[7]` | 6020 相对角 `yaw_rel` (deg) |
| `tx[3]` | 拨弹 3508 目标转速 (rpm) | `tx[8]` | 底盘陀螺仪 `INS_gyro[2]` (rpm) |
| `tx[4]` | 拨弹 3508 实际转速 (rpm) | `tx[9]` | 双板状态码 (`imu_ready*10 + fric_ready`) |

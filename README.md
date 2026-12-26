# 果冻步兵 (`guodongbubin`) 双 C 板电控固件

基于两块 **RoboMaster 开发板 C 型 (STM32F407IGH6)** 的步兵机器人双板电控单仓工程（Monorepo），采用 **STM32CubeMX + HAL + FreeRTOS** 架构，**Keil MDK-ARM (AC5)** 编译开发：

```text
guodongbubin/
├── chassis/            ← 底盘 C 板工程 (底盘麦轮 + Yaw 6020 闭环 + 拨弹 3508 + VOFA+)
├── gimbal/             ← 云台 C 板工程 (DR16 接收机 + 云台 BMI088 惯导 + 摩擦轮 + 达妙双关节)
├── README.md           ← 架构总览与双板协议
├── CONTROL_GUIDE.md    ← 详细补偿原理与全参数手册
└── *.tabviews.json     ← VOFA+ 波形布局文件
```

---

## 一、双 C 板硬件拓扑与三条独立 CAN 分配

三条 CAN 总线物理完全隔离，零 ID 冲突：

| 总线 | 挂载设备 | 控制帧 ID (TX) | 反馈帧 ID (RX) | 负责任务 |
| :--- | :--- | :--- | :--- | :--- |
| **底盘 CAN1** (1 Mbps) | 底盘 M3508 × 4 (ID 1~4) | `0x200` (`±16384`) | `0x201 ~ 0x204` | 底盘 `Motor_Task` (1 kHz) |
| **底盘 CAN1** (1 Mbps) | **云台 Yaw GM6020 (ID 1，电流模式)** | **`0x1FE` (`±16000`)** | **`0x205`** | **底盘 `Gimbal_Task` (1 kHz)** |
| **底盘 CAN1** (1 Mbps) | 拨弹 M3508 (ID 6) | `0x1FF` 字节 `[2..3]` (`±16000`) | `0x206` | 底盘 `Shoot_Task` (1 kHz) |
| **底盘 CAN2 ↔ 云台 CAN1** | **过滑环双板专用通信干线** | `0x301` (1 kHz) / `0x302` (200 Hz) | 同左 | 云台 `Gimbal_Task` → 底盘 `CAN2 RX` |
| **云台 CAN2** (1 Mbps) | 摩擦轮 × 2 (ID 1 & ID 2) | `0x200` 字节 `[0..3]` (`±16384`) | `0x201` / `0x202` | 云台 `Shoot_Task` (1 kHz) |
| **云台 CAN2** (1 Mbps) | 达妙上关节 `DM-J4310` (ID 1) + 下关节 `DM-J4340` (ID 2) | `0x001` / `0x002` (MIT) | `0x11` / `0x12` | 云台 `DM_Motor_Task` (200 Hz) |

- **遥控接收**：DT7 / DR16 接收机插在 **云台 C 板 `USART3 (DBUS)`**，经 `0x302` 同步到底盘，双板各自具备超时断联保护（`100 ms` / `50 ms`）。
- **波形调试**：底盘 C 板 `USART6 DMA (921600 bps)` 输出 **VOFA+ `JustFloat`** 10 通道联合遥测。

### 双板 CAN 通信协议（云台 CAN1 → 底盘 CAN2）

| 帧 ID | 周期 | 字节布局（8 Bytes） | 作用 |
| :--- | :--- | :--- | :--- |
| **`0x301`** | **1 kHz** | `[0..3]` `float gimbal_yaw` (rad)<br>`[4..7]` `float gimbal_gyro_z` (rad/s) | 云台惯导世界系绝对航向角与 Z 轴角速度，直供底盘 1 kHz Yaw 闭环 |
| **`0x302`** | **200 Hz** | `[0..1]` `int16_t ch0`、`[2..3]` `ch2`、`[4..5]` `ch3`<br>`[6]` `flags` (`bit0=safe_stop`, `bit1..2=s0`, `bit3..4=s1`, `bit5=imu_ready`, `bit6=fric_ready`)<br>`[7]` 滚动心跳 `seq` | 同步遥控通道、急停/拨杆、惯导校准完成标志、摩擦轮 0.5 s 就绪联锁标志及断线心跳 |

---

## 二、核心架构：围绕 Yaw GM6020 的双板惯导绝对自稳控制

本车 Yaw 轴采用 **GM6020 经 1:1 同步带驱动大惯量云台（含两颗达妙 + 摩擦轮）**，是典型的大惯量、柔性传动、非同位控制对象。现行方案围绕 GM6020 构建了以下闭环框架（代码位于 [Gimbal_Task.h](chassis/MDK-ARM/Application/Gimbal/Gimbal_Task.h) 与 [Gimbal_Task.c](chassis/MDK-ARM/Application/Gimbal/Gimbal_Task.c)，云台侧发送见 [gimbal/Gimbal_Task.c](gimbal/MDK-ARM/Application/Gimbal/Gimbal_Task.c)）：

```mermaid
flowchart LR
    subgraph UP["云台 C 板 (guodongbubin--up)"]
        U_IMU["云台 BMI088 (1kHz)<br/>开机 1.5s 静止零漂校准"]
        U_RC["DR16 接收机 (USART3)"]
        U_IMU -->|"CAN1 0x301 (1kHz)<br/>gimbal_yaw, gimbal_gyro_z"| LINK["滑环 CAN 干线"]
        U_RC -->|"CAN1 0x302 (200Hz)<br/>ch0, safe_stop, imu_ready"| LINK
    end

    subgraph DOWN["底盘 C 板 (guodongbubin) — Gimbal_Task (1kHz)"]
        LINK -->|"CAN2 RX"| RX["gimbal_board_rx"]
        RX -->|"ch0"| Expo["无缝死区 + 立方曲线 + LPF"]
        Expo -->|"omega_cmd"| Int["世界系目标角积分<br/>±0.2 rad 超前限幅"]
        Expo -->|"1.0 × omega_cmd"| RCFF["摇杆速度前馈"]
        Int -->|"yaw_angle_set"| Err["rad_format 过零误差<br/>±0.003 rad 无缝死区"]
        RX -->|"- gimbal_yaw"| Err
        Err --> PosPID["位置环 PD<br/>Kp=150, Kd=4.0, 积分分离"]
        PosPID -->|"pos_out"| SumSpd["speed_set"]
        RCFF --> SumSpd
        SumSpd --> SpdPID["速度环 P<br/>Kp=320, Ki=0"]
        RX -->|"- gimbal_gyro_z (连续浮点)"| SpdPID
        D_Gyro["底盘 INS_gyro2"] -->|"纯开环 ±3rpm 窄过渡"| FricFF["库仑动摩擦力前馈 (±2500)"]
        SpdPID --> SumCur["raw_cur"]
        FricFF --> SumCur
        SumCur --> Notch["35Hz 二阶陷波器 (Q=1.5)"]
        Notch --> LPF["18Hz 二阶巴特沃斯低通"]
        LPF --> Out["±16000 限幅 -> CAN1 0x1FE<br/>GM6020 电流模式"]
        ECD["6020 编码器 ecd (0x205)"] -->|"yaw_relatively_angle"| CH["底盘无头模式 / 底盘跟随"]
    end
```

### Yaw 6020 八大关键设计
1. **GM6020 电流闭环模式 (`0x1FE`)**：开启电机内部电流环，直接以 `±16000`（`±3 A`）控力矩，摆脱电压模式受电池压降与反电动势的影响。
2. **云台 IMU 直测世界系闭环（小陀螺绝对自稳）**：
   - 外环位置直接反馈云台 `gimbal_yaw`，内环速度直接反馈云台连续浮点 `gimbal_gyro_z`；
   - **彻底绕过** 1:1 同步带偏心/齿隙误差、6020 `1 rpm` 整数速度量化台阶以及底盘旋转向心加速度干扰；
   - 6020 编码器 `ecd` 不再参与云台闭环，专职计算 `yaw_relatively_angle` 供底盘无头模式与底盘跟随使用。
3. **单程零延迟闭环分工**：6020 接在底盘 CAN1，因此由云台每 1 ms 单向推送 8 字节 `(yaw, gyro_z)`（传输仅 0.11 ms），底盘本板算完立刻发 `0x1FE`，避免双程通信延迟。
4. **摇杆手感整形与超前限幅**：右摇杆经 `±5` 无缝死区 → `0.6` 权重立方 Expo 曲线 → `15 ms` 一阶低通 + 松手截尾归零，积分目标角叠加 `±0.2 rad` 超前角限幅防松手回弹。
5. **位置环 PD 抗超调**：采用 `KP = 150.0f`、`KI = 0.0f`、`KD = 4.0f` + `±0.003 rad` 无缝死区 + 积分分离，适配云台 IMU 平滑反馈，消除左右调头急停超调。
6. **底盘陀螺仪纯开环库仑动摩擦力前馈 (`±2500`，`±3 rpm` 过渡)**：
   - 慢推摇杆过 3 rpm 立即破除同步带/滑环静摩擦，彻底消除“一格一格”粘滑卡顿；
   - 小陀螺启动瞬间依据底盘自身 `INS_gyro[2]` 提前注入反向摩擦力补偿，不等云台偏转就抵消 ~90% 阻力，且因纯开环绝不激发高频啸叫。
7. **双级电流滤波器镇住同步带非同位共振**：
   - **35 Hz 二阶陷波器 (`Q = 1.5`)**：精准挖掉同步带 28~44 Hz 扭转爆振峰；
   - **18 Hz 二阶巴特沃斯低通 (`Q = 0.7071`)**：0~3 Hz 保持满刚度低滞后（仅 9°），35~50 Hz 强衰减 4~8 倍，使 `SPEED_KP` 可拉至 `320.0f` 仍完全静音。
8. **五重防飞车安全兜底**：`CHASSIS_NO_MOVE`、双板遥控超时 `board_rc_is_lost()`（100 ms）、云台惯导超时 `board_imu_is_lost()`（50 ms）、云台 `safe_stop`、开机零漂未完成 `!imu_ready` 任一成立，立即调用 `gimbal_disable()` 清空全部 PID/滤波器状态并持续发送 `0` 电流。

---

## 三、其余子系统概要

- **底盘控制（底盘 `Motor_Task`，1 kHz）**：左拨杆 **上=无头模式**（右拨杆上开小陀螺 `CHASSIS_SPIN_WZ = 500`）、**中=普通模式**、**下=底盘跟随模式**（`CHASSIS_RECENTER`，车头通过 `yaw_relatively_angle` PD 自动对齐云台）。
- **发射联锁（云台 `Shoot_Task` + 底盘 `Shoot_Task`，1 kHz）**：左拨轮正向 `>300` 长按 500 ms 启动云台 CAN2 双摩擦轮，运转满 0.5 s 后通过 `0x302` 置位 `fric_ready`，底盘 CAN1 拨弹 M3508（`1200 rpm ≈ 15.2 发/秒`）收到后启动，带双条件堵转检测（`|rpm|<150` 且 `|cur|>8000` 持续 250 ms）→ 自动反转 200 ms 退弹 → 连卡 3 次停机保护。
- **达妙双关节折叠与 Pitch（云台 `DM_Motor_Task`，200 Hz）**：上电对齐后默认进入上位（`-π/2`），左拨轮负向 `<-300` 长按 300 ms 切换折叠/抬升（`1.5 rad/s`）；折叠前抬头先低头、折叠全程保持 `+0.25 rad` 朝下偏置防顶限位、到底回 0° 水平；仅最高处到位后解锁右摇杆 ±20° Pitch（并预留云台 IMU 绝对 Pitch 自稳开关）。

---

## 四、详细手册与编译

- 完整前馈/补偿原理、全模块变量与宏参数字典见：**[CONTROL_GUIDE.md](CONTROL_GUIDE.md)**。
- 使用 **Keil MDK-ARM (V5 / ARM Compiler 5.06)** 分别打开以下两个工程编译烧录：
  - **底盘 C 板**：`chassis/MDK-ARM/chassis_task.uvprojx`
  - **云台 C 板**：`gimbal/MDK-ARM/chassis_task.uvprojx`

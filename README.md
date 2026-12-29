# 果冻步兵 (`guodongbubin`) 双 C 板电控固件

基于两块 **RoboMaster 开发板 C 型 (STM32F407IGH6)** 的步兵机器人双板电控单仓工程（Monorepo），采用 **STM32CubeMX + HAL + FreeRTOS** 架构，**Keil MDK-ARM (AC5)** 编译开发：

```text
guodongbubin/
├── chassis/            ← 底盘 C 板工程 (底盘麦轮 + Yaw 6020 闭环 + 拨弹 3508 + VOFA+)
├── gimbal/             ← 云台 C 板工程 (DR16 接收机 + 云台 BMI088 惯导 + 摩擦轮 + 达妙双关节)
├── README.md           ← 架构总览与双板协议
├── CONTROL_GUIDE.md    ← 详细补偿原理与全参数手册
├── FIX_REPORT.md       ← 全链路 32 项缺陷排查与修复清单说明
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
| **底盘 CAN2 ↔ 云台 CAN1** | **过滑环双板专用通信干线** | `0x301` (1 kHz) / `0x302` (200 Hz) | 同左 | 云台 `INS_task` & `Gimbal_Task` → 底盘 `CAN2 RX` |
| **云台 CAN2** (1 Mbps) | 摩擦轮 × 2 (ID 1 & ID 2) | `0x200` 字节 `[0..3]` (`±16384`) | `0x201` / `0x202` | 云台 `Shoot_Task` (1 kHz) |
| **云台 CAN2** (1 Mbps) | 达妙上关节 `DM-J4310` (ID 1) + 下关节 `DM-J4340` (ID 2) | `0x001` / `0x002` (MIT) | `0x11` / `0x12` | 云台 `DM_Motor_Task` (200 Hz) |

- **遥控接收**：DT7 / DR16 接收机插在 **底盘 C 板 `USART3 (DBUS)`**，底盘直读零延迟控车/Yaw/拨弹，并以 `200 Hz` 经 `0x303` 转发至云台控摩擦轮与达妙；双板均具备超时断联、帧合法性校验与滚动心跳冻结保护（`100 ms` / `50 ms`）。
- **波形调试**：底盘 C 板 `USART6 DMA (921600 bps)` 输出 **VOFA+ `JustFloat`** 10 通道同拍联合遥测。

### 双板与视觉自瞄 CAN 通信协议（云台 CAN1 ↔ 底盘 CAN2 ↔ 视觉 NUC）

| 帧 ID | 周期与触发源 | 字节布局（8 Bytes） | 作用 |
| :--- | :--- | :--- | :--- |
| **`0x301`** | **1 kHz**（云台 `INS_task` → 底盘） | `[0..3]` `float gimbal_yaw` (rad)<br>`[4..7]` `float gimbal_world_gyro_z` (rad/s) | 云台惯导世界系绝对航向角与四元数投影世界系竖直轴角速度 |
| **`0x302`** | **200 Hz**（云台 `Gimbal_Task` → 底盘） | `[0..5]` 保留、`[6]` `flags` (`safe_stop / imu_ready / fric_ready / dm_folded`)、`[7]` `seq` | 同步云台惯导就绪、摩擦轮就绪、达妙折叠态及滚动心跳 |
| **`0x303`** | **200 Hz**（底盘 `Gimbal_Task` → 云台） | `[0..1]` `int16 ch1`、`[2..3]` `int16 ch4`<br>`[4]` `flags` (`safe_stop / s0 / s1`)、`[5..6]` `0`、`[7]` `seq` | 底盘转发本地 DR16 遥控通道（Pitch 摇杆、左拨轮、急停/拨杆）与滚动心跳给云台 |
| **`0x0FF`** | **视觉 NUC → 双板同收** | `[0]` `control`、`[1]` `shoot`、`[2..3]` `yaw×1e4`<br>`[4..5]` `pitch×1e4`、`[6..7]` `dist×1e4` (大端 `int16`) | `sp_vision_25` 下发世界系绝对目标角与开火建议（底盘直收控 Yaw、云台直收控达妙 Pitch，`200 ms` 超时自动退回手动） |
| **`0x100`** | **500 Hz**（云台 `INS_task` → NUC） | `[0..7]` `int16 × 4` 四元数 `[x, y, z, w] × 1e4` | 上报云台 BMI088 姿态四元数供视觉 EKF 与时间同步 |
| **`0x101`** | **40 Hz**（云台 `Gimbal_Task` → NUC） | `[0..1]` `bullet_speed×1e2`、`[2]` `mode`、`[3]` `shoot_mode`、`[4..5]` `ft_angle` (`DLC=6`) | 上报弹速与自瞄开关状态（右拨杆上档 `mode=1`） |

### 遥控器正交操作逻辑（DT7 / DR16）

| 通道 / 拨杆 | 上档 (`UP`) | 中档 (`MID`) | 下档 (`DOWN`) |
| :--- | :--- | :--- | :--- |
| **右拨杆 `s[0]`**（总开关 / 自瞄） | **开启自瞄**（有目标视觉接管，无目标无缝保持手动） | **手动模式**（关闭自瞄） | **全局下电 / 急停**（达妙阻尼缓降 600 ms 后失能） |
| **左拨杆 `s[1]`**（底盘模式） | **无头 + 开启小陀螺** | **无头（关闭小陀螺）** | **底盘跟随（关闭小陀螺）** |
| **左拨轮 `ch[4]`** | 正向 `>300` 长按 `500 ms`：摩擦轮 + 拨弹 | — | 负向 `<-300` 长按 `300 ms`：达妙升降/折叠切换 |

---

## 二、核心架构：围绕 Yaw GM6020 的双板惯导绝对自稳控制

本车 Yaw 轴采用 **GM6020 经 1:1 同步带驱动大惯量云台（含两颗达妙 + 摩擦轮）**，是典型的大惯量、柔性传动、非同位控制对象。现行方案围绕 GM6020 构建了以下闭环框架（代码位于 [Gimbal_Task.h](chassis/MDK-ARM/Application/Gimbal/Gimbal_Task.h) 与 [Gimbal_Task.c](chassis/MDK-ARM/Application/Gimbal/Gimbal_Task.c)，云台侧发送见 [INS_task.c](gimbal/MDK-ARM/Application/INS/INS_task.c) 与 [gimbal/Gimbal_Task.c](gimbal/MDK-ARM/Application/Gimbal/Gimbal_Task.c)）：

```mermaid
flowchart LR
    subgraph UP["云台 C 板 (gimbal/)"]
        U_IMU["云台 BMI088 (1kHz, 40°C 恒温)<br/>静止门控零漂校准 + 四元数世界系投影"]
        U_RC["DR16 接收机 (USART3 双缓冲)"]
        U_IMU -->|"CAN1 0x301 (1kHz 事件直发)<br/>gimbal_yaw, world_gyro_z"| LINK["滑环 CAN 干线"]
        U_RC -->|"CAN1 0x302 (200Hz)<br/>ch0, flags(含dm_folded), seq"| LINK
    end

    subgraph DOWN["底盘 C 板 (chassis/) — Gimbal_Task (1kHz osDelayUntil)"]
        LINK -->|"CAN2 RX 原子快照"| RX["up_snap"]
        RX -->|"ch0"| Expo["无缝死区 + 立方曲线 + LPF"]
        Expo -->|"omega_cmd"| Int["世界系目标角积分<br/>±0.2 rad 超前限幅"]
        Expo -->|"1.0 × omega_cmd"| RCFF["摇杆速度前馈"]
        Int -->|"yaw_angle_set"| Err["rad_format 过零误差<br/>±0.003 rad 无缝死区"]
        RX -->|"- gimbal_yaw"| Err
        Err --> PosPID["位置环 P + 细调抗饱和 I<br/>+ 直接陀螺速率阻尼 D"]
        PosPID -->|"pos_out"| SumSpd["speed_set"]
        RCFF --> SumSpd
        SumSpd --> SpdPID["速度环 P (Kp=320)<br/>折叠态 ×0.85 增益调度"]
        RX -->|"- world_gyro_z"| SpdPID
        SpdPID --> LPF["18Hz 二阶巴特沃斯低通<br/>(仅滤反馈回路)"]
        D_Gyro["底盘 INS_gyro2"] -->|"无缝死区 + ±3rpm 窄过渡"| FricFF["零滞后库仑摩擦力前馈 (±2500)"]
        LPF --> SumCur["pre_notch_cur"]
        FricFF --> SumCur
        SumCur --> Notch["35Hz 二阶陷波器 (Q=1.5)"]
        Notch --> Out["±16000 × YAW_ECD_DIR_SIGN<br/>-> CAN1 0x1FE GM6020"]
        ECD["6020 编码器 ecd (0x205)"] -->|"yaw_relatively_angle"| CH["底盘无头旋转矩阵 / 底盘跟随"]
    end
```

### Yaw 6020 九大关键设计
1. **GM6020 电流闭环模式 (`0x1FE`)**：开启电机内部电流环，直接以 `±16000`（`±3 A`）控力矩，摆脱电压模式受电池压降与反电动势的影响。
2. **云台 IMU 世界系直测闭环（含四元数竖直轴角速度投影）**：
   - 外环位置直接反馈云台 `gimbal_yaw`，内环速度直接反馈四元数投影后的世界系竖直轴角速度 `world_gyro_z`（消除达妙 Pitch 抬头/低头导致的陀螺仪轴向余弦失配）；
   - 彻底绕过 1:1 同步带偏心/齿隙误差与 6020 `1 rpm` 整数速度量化台阶；6020 编码器 `ecd` 专职计算 `yaw_relatively_angle` 供底盘无头模式与底盘跟随使用。
3. **事件驱动单程零抖动链路**：云台 `INS_task` 解算完姿态立即在同一微秒级上下文直发 `0x301`，底盘通过关中断原子快照 `get_gimbal_board_rx_snapshot()` 读取并严格以 `1 kHz osDelayUntil` 闭环。
4. **摇杆手感整形、超前限幅与无感模式切换**：右摇杆经 `±5` 无缝死区 → `0.6` 权重立方 Expo 曲线 → `15 ms` 一阶低通 + 松手截尾归零，积分目标角带 `±0.2 rad` 超前限幅；仅从下电态 `CHASSIS_NO_MOVE` 唤醒时重锁目标角，活跃模式切换零顿挫。
5. **细调区抗饱和积分 + 直接世界系速率阻尼**：在松手且 $|e| < 0.08\,\text{rad}$ 细调区内启用小限幅积分（`KI = 0.12, MAX_IOUT = 15 rpm`）彻底消除 `~3°` 静摩擦死区静差，推杆或大角度转向时自动平滑泄放防超调；速率阻尼直接取 `-KD * yaw_world_gyro_rads`，无目标阶跃微分冲击。
6. **反馈/前馈解耦滤波架构**：`18 Hz` 二阶巴特沃斯低通**仅作用于反馈 PID 电流**，底盘陀螺仪开环库仑动摩擦力前馈（`±2500`）旁路低通实现零相位滞后切入，合并后再统一过 `35 Hz` 二阶陷波器滤除同步带扭转谐振能量。
7. **达妙折叠态惯量增益调度**：通过 `0x302` 实时感知 `dm_folded`，在达妙折叠或升降过渡大惯量姿态下自动按 `0.85x` 缩放反馈增益，保证全姿态稳定裕度。
8. **三向物理极性完全解耦**：独立提供 `YAW_ECD_DIR_SIGN`、`GIMBAL_IMU_YAW_SIGN`、`CHASSIS_IMU_YAW_SIGN` 三个方向宏，互不干扰。
9. **六重防飞车安全兜底**：`CHASSIS_NO_MOVE`、双板遥控超时/心跳冻结 `board_rc_is_lost()`（100 ms）、云台惯导超时 `board_imu_is_lost()`（50 ms）、云台 `safe_stop`、云台 `!up_snap.imu_ready`、底盘 `!get_INS_cali_done()` 任一成立，立即调用 `gimbal_disable()` 清空全部状态并持续发送 `0` 电流。

---

## 三、其余子系统概要

- **底盘控制（底盘 `Motor_Task`，1 kHz `osDelayUntil`）**：正交旋转矩阵无头解算 + 四轮 `8500 rpm` 等比例防饱和缩放（小陀螺叠高速平移不跑偏）+ 平移/旋转斜坡平滑 + `40000` 四轮总电流限幅 + 6020 掉线自动退化保护 + 测量微分底盘跟随（`CHASSIS_RECENTER`）。
- **发射联锁（云台 `Shoot_Task` + 底盘 `Shoot_Task`，1 kHz `osDelayUntil`）**：非阻塞 `1 ms` 开机提示音状态机；左拨轮正向 `>300` 长按 500 ms 启动双摩擦轮（默认 `1000 rpm`，带滑行热重启转速衔接），运转满 `500 ms` 经 `0x302` 置位 `fric_ready` 解锁底盘拨弹（可选宏 `FRIC_SPEED_CHECK_ENABLE` 启用掉速切断，默认关闭；底盘含拨弹电机在线看门狗与卡弹自动反转退弹保护）。
- **达妙双关节折叠与 Pitch（云台 `DM_Motor_Task`，200 Hz `osDelayUntil`）**：强制等待云台 BMI088 静止零偏校准完成且双达妙在线后才使能对齐；急停/断联先经 `600 ms` 纯被动粘滞阻尼缓降（`DM_STATE_DAMPING_STOP`）防高位砸击；内置二连杆余弦重力补偿、速度前馈低通、故障/丢使能帧自动恢复以及闭环积分 Pitch 自稳接口。

---

## 四、详细手册与编译

- 完整前馈/补偿原理、全模块变量与宏参数字典见：**[CONTROL_GUIDE.md](CONTROL_GUIDE.md)**。
- 全链路缺陷分析、修复对照表与上车核对步骤见：**[FIX_REPORT.md](FIX_REPORT.md)**。
- 使用 **Keil MDK-ARM (V5 / ARM Compiler 5.06)** 分别打开以下两个工程编译烧录：
  - **底盘 C 板**：`chassis/MDK-ARM/chassis_task.uvprojx`
  - **云台 C 板**：`gimbal/MDK-ARM/chassis_task.uvprojx`

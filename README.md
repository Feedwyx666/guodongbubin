# 果冻步兵 (guodongbubin) 电控固件

基于 **RoboMaster 开发板 C 型 (STM32F407IGH6)** 的步兵机器人下位机工程，采用 **STM32CubeMX + HAL + FreeRTOS** 架构，使用 **Keil MDK-ARM** 编译开发。

---

## 一、硬件架构与 CAN 分配

- **主控安装**：C 板竖直安装于**底盘**（`INS_task` 内已配置 BMI088 竖装旋转矩阵解算底盘航向角与角速度，并加入小陀螺向心加速度门控）。
- **底盘驱动**：4 × DJI M3508（麦克纳姆轮）。
- **云台 Yaw**：DJI GM6020（1:1 同步带传动，**电流控制模式 `0x1FE`**）。
- **发射机构**：2 × 摩擦轮电机（CAN2 ID 1 & 2）+ 1 × DJI M3508 拨弹电机（CAN1 ID 6）。
- **折叠抬升 + Pitch**：下关节达妙 `DM-J4340-2EC`（CAN2 ID 2）+ 上关节达妙 `DM-J4310-2EC`（CAN2 ID 1），双 MIT 模式同步保持水平。
- **遥控接收**：DT7 / DR16（USART3 DMA + 空闲中断接收，带 100 ms 超时失联保护）。
- **波形调试**：USART6 DMA `921600 bps`，**VOFA+ `JustFloat`** 协议实时遥测。

| 总线 | 设备 | 控制帧 ID | 反馈帧 ID |
| :--- | :--- | :--- | :--- |
| **CAN1** (1 Mbps) | 底盘 M3508 × 4 (ID 1~4) | `0x200` (`±16384`) | `0x201 ~ 0x204` |
| **CAN1** (1 Mbps) | 云台 Yaw GM6020 (ID 1，电流模式) | `0x1FE` (`±16000`) | `0x205` |
| **CAN1** (1 Mbps) | 拨弹 M3508 (ID 6) | `0x1FF` 字节 `[2..3]` (`±10000`) | `0x206` |
| **CAN2** (1 Mbps) | 摩擦轮 × 2 (ID 1 & ID 2) | `0x200` 字节 `[0..3]` (`±16384`) | `0x201` / `0x202` |
| **CAN2** (1 Mbps) | 达妙上关节 `DM-J4310` (ID 1，MIT) | `0x001` | `0x11` |
| **CAN2** (1 Mbps) | 达妙下关节 `DM-J4340` (ID 2，MIT) | `0x002` | `0x12` |

---

## 二、遥控器操作映射

| 摇杆 / 拨杆 | 通道 | 功能说明 |
| :--- | :--- | :--- |
| **右拨杆** (`GLOBAL_STOP_CHANNEL`) | `rc.s[0]` | **下**：全局急停断电（最高优先级，全车发 0 / 达妙失能）<br>**中**：正常供电，关闭小陀螺 (`SPIN_OFF`)<br>**上**：无头模式下开启小陀螺 (`SPIN_ON`) |
| **左拨杆** (`CHASSIS_MODE_CHANNEL`) | `rc.s[1]` | **上**：无头模式 (`CHASSIS_HEADLESS`)<br>**中**：普通车体模式 (`CHASSIS_NORMAL`)<br>**下**：回正模式 (`CHASSIS_RECENTER`，预留) |
| **左摇杆** | `ch[3]` / `ch[2]` | 底盘前后平移 / 横移（无头模式）或自转（普通模式） |
| **右摇杆横向** | `ch[0]` | 云台 Yaw 轴无极角速度控制 |
| **右摇杆纵向** | `ch[1]` | 云台抬升态 Pitch 角度增量调节（限幅 **±20°**；下降态自动平滑回 **0°** 锁定水平） |
| **左拨轮正向** (`ch[4] > 300`) | `ch[4]` | 长按满 **500 ms** 启动摩擦轮，**0.5 s** 后自动开启拨弹；松开（`< 50`）立即发 0 电流全停 |
| **左拨轮负向** (`ch[4] < -300`) | `ch[4]` | 长按满 **300 ms** 触发一次达妙抬升 / 折叠状态切换（上位 `-π/2` ↔ 下位 `0` 循环） |

---

## 三、底盘控制逻辑 (`Motor_Task`，10 ms 周期)

代码位于 `MDK-ARM/Application/FricMotor/Motor.c`：

1. **安全与模式仲裁 (`chassis_set_mode`)**
   - 左拨杆切换底盘运行模式，右拨杆控制急停与小陀螺开关。
   - **失联与急停保护**：当右拨杆拨下、`rc_is_lost()` 检测到超过 `100 ms` 未收到合法 DBUS 帧、或 `RC_data_is_error()` 判定通道异常时，强制覆盖为 `CHASSIS_NO_MOVE`，四轮直接下发 `0` 电流并调用 `PID_clear()`。
2. **多模式车体速度生成 (`chassis_set_speed`)**
   - **普通模式 (`CHASSIS_NORMAL`)**：按底盘自身坐标系运动，`vx = ch[3]`，`vy = 0`，`wz = ch[2]`。
   - **无头模式 (`CHASSIS_HEADLESS`)**：实时读取云台相对底盘偏角 `yaw_relatively_angle`，将左摇杆平移向量按相对角旋转至底盘车体系，支持**边小陀螺自转边全向平移**。
3. **麦轮逆解算与速度闭环 (`chassis_calculate_wheelspeed`)**
   - 按麦克纳姆轮几何关系解算四轮目标转速并经 4 路独立 M3508 速度环 PID 下发至 CAN1 `0x200`。

---

## 四、云台 Yaw 控制逻辑 (`Gimbal_Task` + `INS_task`，1 ms 周期)

代码位于 `MDK-ARM/Application/Gimbal/Gimbal_Task.c` 与 `MDK-ARM/Application/INS/INS_task.c`：

```
右摇杆 ch[0] ──> 无缝死区 + 立方曲线 + 低通滤波 ──> 期望角速度 omega_cmd
                                                        │
                     ┌──────────────────────────────────┼──> 摇杆速度前馈 ┐
                     ▼ (积分 + ±0.2 rad 超前限幅)        │                │
              世界系目标角 yaw_angle_set                 │                ▼
                     │ (+)                              │          前馈转速 ff_rpm ──> 动摩擦力前馈 (±2700)
                     ▼                                  │                │ (+)                 │
             rad_format 过零点误差 ──> 无缝微小死区 ──> 位置环 P(130) ──> (+) ──> speed_set     │ (+)
                     ▲ (-)                                               ▲ (-)     │           ▼
                     │                                                   │         └─> 速度环 P(80) ─> 35Hz 陷波器 ─> 轻度低通 ─> CAN1 0x1FE
      世界系当前角 yaw_angle_ins                              底盘陀螺仪 Z 轴反向前馈
    (底盘 INS_angle[0] + 云台相对角 yaw_rel)                       (INS_gyro[2] 滤波+死区)
```

1. **底盘 IMU 姿态解算与向心加速度门控 (`INS_task`)**
   - C 板竖装于底盘，1 kHz SPI DMA 采样 BMI088 并旋转至车体系。
   - 检测到小陀螺旋转（`|INS_gyro[2]| > 0.5 rad/s`）或加速度模长平方偏离重力区间 `[70, 125]` 时屏蔽加速度计修正（退化为纯陀螺仪四元数积分），防止向心加速度干扰 AHRS 姿态，停转后自动恢复。
2. **串级闭环 + 抗谐振与动摩擦前馈 (`gimbal_control_loop`)**
   - **电流模式控制**：GM6020 开启内部电流环，通过 CAN1 `0x1FE` 下发电流指令（`±16000`）。
   - **位置环防饱和**：`GIMBAL_YAW_POSITION_KP = 130.0f`、`KI = 0.0f`，推杆或大误差期间自动清零积分，彻底杜绝松手回转。
   - **纯开环动摩擦力前馈**：依据开环前馈 `ff_rpm` 方向叠加 `±2700` 电流（`±15 rpm` 内线性过渡），在不增加闭环增益的前提下抵消同步带/滑环阻力，将小陀螺稳态角度拖尾压缩至 `~1.3°`。
   - **35 Hz 二阶陷波滤波器**（`fs=1000Hz, f0=35Hz, Q=1.5`）+ 轻度一阶低通（`α=0.55`）：精准抑制同步带扭转模态引起的 28~44 Hz 爆振发声。

---

## 五、发射机构控制逻辑 (`Shoot_Task`，1 ms 周期)

代码位于 `MDK-ARM/Application/Shoot/Shoot.c` / `Shoot.h`：

1. **最高优先级急停**：遥控器失联、数据异常或 `rc.s[0] == RC_SW_DOWN` 时，立即清零全部 PID 并向摩擦轮（CAN2 `0x200`）与拨弹电机（CAN1 `0x1FF`）持续发送 `0` 电流。
2. **摩擦轮软启动与闭环**：长按 `rc.ch[4] > 300` 满 `500 ms` 后，CAN2 ID 1 & 2 摩擦轮以 `20 rpm/ms` 斜坡软启动至 `9000 rpm`（1 kHz 速度环 PID：`KP=8.0, KI=0.8`）；松开拨轮（`< 50`）立即发 `0` 电流全停。
3. **0.5 s 延时拨弹与堵转退弹保护**：
   - 摩擦轮启动计满 `500 ms` 后开启 CAN1 ID 6 拨弹 M3508 速度闭环（`TRIGGER_TARGET_RPM = 2000 rpm`，`TRIGGER_DIR = -1.0f`）。
   - **堵转状态机 (`TRIGGER_STATE_RUN` / `REVERSE` / `LOCKED`)**：若 `|speed_rpm| < 150 rpm` 且 `|cur| > 6000` 持续满 `250 ms`，自动以 `-1500 rpm` 反转退弹 `200 ms` 后恢复正转；连续堵转超过 `3` 次仍解不开则进入 `TRIGGER_STATE_LOCKED` 发 `0` 电流停机保护，松开拨轮即可复位。

---

## 六、达妙双关节折叠抬升与 Pitch 控制 (`DM_Motor_Task`，5 ms 周期)

代码位于 `MDK-ARM/Application/DM_Motor/dm_task.c` / `dm_task.h`：

1. **状态机流转 (`switch (dm_lift_state)`)**
   - `DM_STATE_DISABLED`：最高优先级急停/失联失能态，持续发送失能帧并跟踪当前编码器位置，清零 Pitch 偏移。
   - `DM_STATE_SYNC_UPPER`：退出急停使能后，下关节 4340 保持不动，先以 `0.80 rad/s` 将上关节 4310 缓慢对齐至 `-pos_4340`（水平），完成后**默认进入 `DM_STATE_UP`**。
   - `DM_STATE_UP`（上位 `-π/2`）↔ `DM_STATE_DOWN`（下位 `0`）：长按 `rc.ch[4] < -300` 满 `300 ms` 触发切换；下关节以 `1.05 rad/s`（约 `1.5 s` 走完 `π/2`）斜坡运动，上关节同拍反相跟踪 `-pos_4340` 与 `-vel_4340` 保证升降全程水平。
2. **Pitch 调节与水平锁定**
   - **抬升态 (`DM_STATE_UP`)**：右摇杆上下 (`rc.ch[1]`) 增量调节 Pitch 偏移角（限幅 **±20°**，角速度 `0.60 rad/s`），叠加在上关节 4310 目标角上。
   - **下降态 (`DM_STATE_DOWN`)**：屏蔽右摇杆 Pitch 输入，并通过斜坡平滑将 Pitch 归零锁定在 **0°** 水平位。

---

## 七、工程目录结构

- `MDK-ARM/Application/FricMotor/`：`Motor_Task` —— 底盘模式管理、无头解算、麦轮解算与速度闭环
- `MDK-ARM/Application/Gimbal/`：`Gimbal_Task` —— 云台 Yaw 世界系角度合成、串级前馈、35 Hz 陷波与摩擦力前馈
- `MDK-ARM/Application/Shoot/`：`Shoot_Task` —— 摩擦轮软启动、0.5 s 延时拨弹、堵转自动反转退弹与开机蜂鸣器音乐
- `MDK-ARM/Application/DM_Motor/`：`DM_Motor_Task` & `dm4310_drv` —— 达妙双关节 MIT 水平升降状态机与 Pitch 控制
- `MDK-ARM/Application/INS/`：`INS_task` —— BMI088 SPI DMA 采样、抗向心加速度门控与 AHRS 姿态解算
- `MDK-ARM/Application/Can/`：CAN1 / CAN2 收发中断、临界区保护与电机控制帧封装
- `MDK-ARM/Application/vofa/`：USART6 DMA `JustFloat` 协议遥测发送
- `Inc/remote_control.c/.h`：DT7 / DR16 遥控器协议解析与超时失联检测

## 八、编译与烧录

1. 使用 **Keil MDK-ARM (V5)** 打开 `MDK-ARM/chassis_task.uvprojx`。
2. 编译工程并通过 ST-Link / CMSIS-DAP 下载至 C 板。

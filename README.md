# 果冻步兵 (guodongbubin) 电控固件

基于 **RoboMaster 开发板 C 型 (STM32F407IGH6)** 的步兵机器人下位机工程，采用 **STM32CubeMX + HAL + FreeRTOS** 架构，使用 **Keil MDK-ARM** 编译开发。

---

## 一、硬件架构与 CAN 分配

- **主控安装**：C 板竖直安装于**底盘**（`INS_task` 内已配置 BMI088 竖装旋转矩阵解算底盘航向角与角速度）。
- **底盘驱动**：4 × DJI M3508（麦克纳姆轮）。
- **云台 Yaw**：DJI GM6020（1:1 传动，无额外减速比）。
- **遥控接收**：DT7 / DR16（USART3 DMA + 空闲中断接收，带 100 ms 超时失联保护）。

| 总线 | 设备 | 控制帧 ID | 反馈帧 ID |
| :--- | :--- | :--- | :--- |
| **CAN1** (1 Mbps) | 底盘 M3508 × 4 | `0x200` (`±16384`) | `0x201 ~ 0x204` |
| **CAN1** (1 Mbps) | 云台 Yaw GM6020 | `0x1FF` (电压) / `0x1FE` (电流) | `0x205` |

---

## 二、遥控器操作映射

| 摇杆 / 拨杆 | 通道 | 功能说明 |
| :--- | :--- | :--- |
| **右拨杆** (`GLOBAL_STOP_CHANNEL`) | `rc.s[0]` | **下**：全局急停断电 (`CHASSIS_NO_MOVE`，最高优先级)<br>**中**：正常供电，关闭小陀螺 (`SPIN_OFF`)<br>**上**：无头模式下开启小陀螺 (`SPIN_ON`) |
| **左拨杆** (`CHASSIS_MODE_CHANNEL`) | `rc.s[1]` | **上**：无头模式 (`CHASSIS_HEADLESS`)<br>**中**：普通车体模式 (`CHASSIS_NORMAL`)<br>**下**：回正模式 (`CHASSIS_RECENTER`，预留) |
| **左摇杆** | `ch[3]` / `ch[2]` | 底盘前后平移 / 横移（无头模式）或自转（普通模式） |
| **右摇杆横向** | `ch[0]` | 云台 Yaw 轴无极角速度控制 |

---

## 三、底盘控制逻辑 (`Motor_Task`，10 ms 周期)

代码位于 `MDK-ARM/Application/FricMotor/Motor.c`：

1. **安全与模式仲裁 (`chassis_set_mode`)**
   - 左拨杆切换底盘运行模式，右拨杆控制急停与小陀螺开关。
   - **失联与急停保护**：当右拨杆拨下、`rc_is_lost()` 检测到超过 `100 ms` 未收到合法 DBUS 帧、或 `RC_data_is_error()` 判定通道异常时，强制覆盖为 `CHASSIS_NO_MOVE`，四轮直接下发 `0` 电流并调用 `PID_clear()` 清空积分与历史状态。

2. **多模式车体速度生成 (`chassis_set_speed`)**
   - **普通模式 (`CHASSIS_NORMAL`)**：按底盘自身坐标系运动，`vx = ch[3]`，`vy = 0`，`wz = ch[2]`。
   - **无头模式 (`CHASSIS_HEADLESS`)**：通过 `get_gimbal_yaw_relative_angle_point()` 实时获取云台相对底盘的偏角 `yaw_relatively_angle`，将左摇杆输入的平移向量按该相对角做坐标旋转（`chassis_headless_set_control`），分解为底盘车体系的 `(vx, vy)`，使机器人始终**以当前云台指向为正前方**全向移动；右拨杆推至上档时叠加自转分量 `wz = spin`，实现**边小陀螺自转边全向平移**。

3. **麦轮逆解算与速度闭环 (`chassis_calculate_wheelspeed`)**
   - 按麦克纳姆轮几何关系解算四轮目标转速：
     - `M1 = +vx + vy + R * wz`
     - `M2 = +vx - vy + R * wz`
     - `M3 = -vx - vy + R * wz`
     - `M4 = -vx + vy + R * wz`
   - 乘以速度映射系数 `K` 后，分别送入 4 个独立的 M3508 速度环 PID，计算出的控制电流经 CAN1 `0x200` 发送。

---

## 四、云台 Yaw 控制逻辑 (`Gimbal_Task` + `INS_task`，1 ms 周期)

代码位于 `MDK-ARM/Application/Gimbal/Gimbal_Task.c` 与 `MDK-ARM/Application/INS/INS_task.c`：

```
右摇杆 ch[0] ──> 无缝死区 + 立方曲线 + 低通滤波 ──> 期望角速度 omega_cmd
                                                        │
                     ┌──────────────────────────────────┼──> 摇杆速度前馈 ┐
                     ▼ (积分 + ±0.2 rad 超前限幅)        │                │
              世界系目标角 yaw_angle_set                 │                ▼
                     │ (+)                              │          前馈转速 ff_rpm
                     ▼                                  │                │ (+)
             rad_format 过零点误差 ──> 无缝微小死区 ──> 位置环 P ──> (+) ──┴──> speed_set ──> 速度环 PID ──> CAN1
                     ▲ (-)                                               ▲ (-)
                     │                                                   │
      世界系当前角 yaw_angle_ins                              底盘陀螺仪 Z 轴反向前馈
    (底盘 INS_angle[0] + 云台相对角 yaw_rel)                       (INS_gyro[2] 滤波+死区)
```

1. **底盘 IMU 坐标变换与世界系角度合成 (`gimbal_feed_back`)**
   - 由于 C 板竖装在底盘上，`INS_task` 通过安装旋转矩阵将 BMI088 数据变换至底盘车体系，1 kHz 解算底盘航向角 `INS_angle[0]` 与偏航角速度 `INS_gyro[2]`。
   - 根据 GM6020 编码器 `ecd` 与正前方标定值 `YAW_FRONT_ECD` 计算云台相对底盘夹角 `yaw_rel ∈ [-π, π]`，再与底盘航向角合成为**云台世界系当前角**：
     `yaw_angle_ins = rad_format(INS_angle[0] + YAW_ECD_DIR_SIGN * yaw_rel)`。

2. **摇杆无极手感曲线与超前限幅 (`gimbal_rc_to_omega` & `gimbal_set_control`)**
   - **手感处理**：摇杆原始值依次经过 **无缝死区 (`RC_DEADZONE`)** → **三次方 Expo 曲线**（小杆量细腻微调、满杆保持高转速）→ **一阶低通滤波与松手归零截尾**，输出平滑角速度指令 `omega_cmd`。
   - **目标积分与防甩头**：对 `omega_cmd` 按 `1 ms` 周期积分更新 `yaw_angle_set`；从 `CHASSIS_NO_MOVE` 切入工作模式瞬间自动令 `yaw_angle_set = yaw_angle_ins` 对齐当前朝向。
   - **超前限幅 (`LEAD_LIMIT = 0.2 rad`)**：推杆过程中限制目标角领先实际角不超过 `±0.2 rad`，防止云台受阻后目标角跑远引发松手回弹或跨 `π` 反转。

3. **串级闭环 + 双前馈抗扰 (`gimbal_control_loop`)**
   - **位置环（外环）**：通过 `rad_format(yaw_angle_set - yaw_angle_ins)` 将角度误差折算至 `[-π, π]` 解决过零点跳变，经 `±0.003 rad` 无缝死区抑制静止微抖后由位置环计算纠偏转速 `pos_out`。
   - **双前馈（`ff_rpm`）**：
     - **摇杆角速度前馈**：直接将 `yaw_omega_cmd` 折算为转速前馈，消除纯位置环跟随滞后；
     - **底盘旋转反向前馈**：读取底盘陀螺仪 `INS_gyro[2]`（经一阶低通滤波与 `±0.05 rad/s` 死区），反向补偿底盘转向及小陀螺自转带来的耦合角速度，锁住世界系枪口指向。
   - **速度环（内环）**：将 `pos_out + ff_rpm` 作为 `speed_set`，与 GM6020 实时 `speed_rpm` 做速度环 PID 闭环并通过 CAN1 下发；急停模式下调用 `gimbal_disable()` 清空全部状态并持续发 `0`。

---

## 五、工程目录结构

- `MDK-ARM/Application/FricMotor/`：`Motor_Task` —— 底盘模式管理、无头解算、麦轮解算与速度闭环
- `MDK-ARM/Application/Gimbal/`：`Gimbal_Task` —— 云台 Yaw 世界系角度合成、手感滤波与串级前馈控制
- `MDK-ARM/Application/INS/`：`INS_task` —— BMI088 SPI DMA 采样与 AHRS 姿态解算
- `MDK-ARM/Application/Can/`：CAN1 / CAN2 收发中断与电机控制帧封装
- `MDK-ARM/Application/Shoot/`：`Shoot_Task` —— 发射控制与开机蜂鸣器提示音
- `Inc/remote_control.c/.h`：DT7 / DR16 遥控器协议解析与超时失联检测

## 六、编译与烧录

1. 使用 **Keil MDK-ARM (V5)** 打开 `MDK-ARM/chassis_task.uvprojx`。
2. 编译工程并通过 ST-Link / CMSIS-DAP 下载至 C 板。

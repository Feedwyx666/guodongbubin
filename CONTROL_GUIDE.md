# 果冻步兵 (`guodongbubin`) 控制补偿/前馈汇总与全参数变量手册

> 基于当前工程代码实测整理（2026-12-23），覆盖 **云台 Yaw**、**底盘 IMU**、**达妙双关节折叠与 Pitch**、**底盘麦轮与跟随**、**发射机构** 及 **安全/遥测底层** 六大模块。

---

## 一、相比传统纯 PID 控制，本工程多了哪些前馈、补偿、滤波与保护？

传统步兵基础写法通常是“摇杆直接加减角度 → 位置环 PID → 速度环 PID → 电机电压/电流”。本工程针对**单底盘竖装 IMU + 1:1 同步带大惯量 Yaw + 达妙双关节折叠机构 + 3508 拨弹**的实际物理痛点，额外加入了 **20 项工程补偿、前馈、滤波与保护机制**：

| 编号 | 所属模块 | 机制名称 | 解决的传统控制痛点 | 代码位置 |
| :---: | :--- | :--- | :--- | :--- |
| **1** | **云台 Yaw** | **摇杆无缝死区 + 立方 Expo 曲线 + 一阶低通 + 截尾归零** | 传统线性映射小杆量太窜、大杆量太慢；普通死区过界有阶跃感；浮点滤波无限衰减导致极慢漂移 | [Gimbal_Task.c](MDK-ARM/Application/Gimbal/Gimbal_Task.c#L108-L150) |
| **2** | **云台 Yaw** | **目标超前角限幅 (`LEAD_LIMIT = ±0.2 rad`)** | 云台受阻或加速慢时目标角持续积分跑远，松手后继续猛转或跨 ±π 反转 | [Gimbal_Task.c](MDK-ARM/Application/Gimbal/Gimbal_Task.c#L177-L205) |
| **3** | **云台 Yaw** | **角度误差过零归一化 (`rad_format`) + 无缝微死区 (`±0.003 rad`)** | 跨 ±180° 边界走远路甩头；静止时编码器 1 tick 跳动引发微抖 | [Gimbal_Task.c](MDK-ARM/Application/Gimbal/Gimbal_Task.c#L231-L237) |
| **4** | **云台 Yaw** | **位置环积分分离防饱和** | 推摇杆或大误差时位置环积分疯狂累积，松手后往回倒转 | [Gimbal_Task.c](MDK-ARM/Application/Gimbal/Gimbal_Task.c#L240-L243) |
| **5** | **云台 Yaw** | **双路速度前馈 (`ff_rpm`：摇杆角速度前馈 + 底盘陀螺仪反向解耦前馈)** | 纯位置环跟踪摇杆滞后大；底盘转向/小陀螺时云台被底盘拖着跑，纯靠外环纠偏来不及 | [Gimbal_Task.c](MDK-ARM/Application/Gimbal/Gimbal_Task.c#L248-L259) |
| **6** | **云台 Yaw** | **纯开环库仑动摩擦力前馈 (`±2500`，`±3 rpm` 窄过渡带)** | 同步带+滑环静摩擦导致慢推摇杆“一格一格”粘滑卡顿，且小陀螺期间产生大稳态角度拖尾；纯开环不引入闭环增益，绝对不激发高频啸叫 | [Gimbal_Task.c](MDK-ARM/Application/Gimbal/Gimbal_Task.c#L293-L300) |
| **7** | **云台 Yaw** | **35 Hz 二阶陷波滤波器 (Biquad Notch, `Q = 1.5`)** | 1:1 同步带扭转谐振在 28~44 Hz 剧烈爆振发声，限制速度环 Kp 提不上去 | [Gimbal_Task.c](MDK-ARM/Application/Gimbal/Gimbal_Task.c#L302-L318) |
| **8** | **云台 Yaw** | **18 Hz 二阶巴特沃斯低通滤波器 (`Q = 0.7071`)** | 35~50 Hz 宽频谐振与速度量化噪声使内环无法拉高刚度；该滤波器 0~3 Hz 增益 1.0、相位滞后仅 9°，高频衰减 4~8 倍，让 `SPEED_KP` 可拉至 `320` 仍完全静音 | [Gimbal_Task.c](MDK-ARM/Application/Gimbal/Gimbal_Task.c#L320-L345) |
| **9** | **云台 Yaw** | **GM6020 内部电流闭环模式 (`0x1FE`)** | 传统 `0x1FF` 电压模式受电池电压波动、反电动势和温度影响大；电流模式直接控力矩，线性度和抗扰能力远高于电压模式 | [CAN_receive.h](MDK-ARM/Application/Can/CAN_receive.h#L45) |
| **10** | **底盘 IMU** | **竖装旋转矩阵 + 抗向心加速度门控 (`AHRS_update`)** | C 板竖装于底盘且偏离旋转中心，小陀螺时向心加速度骗歪 AHRS，引发欧拉角 Yaw 二倍频畸变；旋转或线加速度过大时屏蔽加速度计修正，退化为纯陀螺仪四元数积分 | [INS_task.c](MDK-ARM/Application/INS/INS_task.c#L43-L46), [INS_task.c](MDK-ARM/Application/INS/INS_task.c#L264-L274) |
| **11** | **达妙双关节** | **下关节重力矩前馈 (`DM_4340_TFF = -0.4 N·m`)** | 仅靠 MIT 的 `Kp` 顶重力会有稳态下垂且增加发热 | [dm_task.h](MDK-ARM/Application/DM_Motor/dm_task.h#L34) |
| **12** | **达妙双关节** | **上关节反相位置 + 反相速度双前馈同步水平跟踪** | 折叠/抬升过程中若上关节只跟位置不跟速度，会有明显倾角滞后导致枪管点头/抬头 | [dm_task.c](MDK-ARM/Application/DM_Motor/dm_task.c#L165-L169) |
| **13** | **达妙双关节** | **折叠过程“先低头再折叠” + 全程主动低头偏置 (`+0.25 rad`)** | 折叠下降时动态滞后会把枪口带成朝上顶撞机械限位；改为抬头先低头、全程保持朝下偏置、到底平滑回 0° | [dm_task.c](MDK-ARM/Application/DM_Motor/dm_task.c#L270-L298) |
| **14** | **达妙双关节** | **分段安全状态机 + 仅最高处解锁 Pitch + 软件限位保护** | 上电防首帧猛甩（先失能读真实位置 → 仅对齐上关节 → 再同步抬升）；未到最高处屏蔽右摇杆 Pitch，防干涉 | [dm_task.c](MDK-ARM/Application/DM_Motor/dm_task.c#L203-L327) |
| **15** | **底盘** | **无头模式世界系平移向量旋转解算** | 任意云台朝向/小陀螺旋转中，左摇杆始终以枪口方向为“正前方”全向平移 | [Motor.c](MDK-ARM/Application/FricMotor/Motor.c#L87-L104) |
| **16** | **底盘** | **底盘跟随模式无缝死区 PID (`CHASSIS_RECENTER`)** | 左拨杆在下时车头自动转至对齐云台，死区避免对齐后静止微颤，切模式自动清 PID | [Motor.c](MDK-ARM/Application/FricMotor/Motor.c#L172-L190) |
| **17** | **发射机构** | **摩擦轮斜坡软启动 + 0.5 s 延时拨弹联锁** | 防止起转瞬间拉低总线电压；防止摩擦轮未起速就推弹进管导致卡弹 | [Shoot.c](MDK-ARM/Application/Shoot/Shoot.c#L254-L283) |
| **18** | **发射机构** | **拨弹双条件堵转检测 + 自动反转退弹 + 连续堵转停机保护** | 传统纯速度环卡弹后一直满电流硬顶烧电机/扫齿；改为低速+大电流持续 250 ms 自动反转 200 ms 退弹，连卡 3 次锁死保护 | [Shoot.c](MDK-ARM/Application/Shoot/Shoot.c#L293-L378) |
| **19** | **发射机构** | **拨轮长按防误触状态机 (`CH5`)** | 避免误碰拨轮意外启动摩擦轮/触发折叠 | [Shoot.c](MDK-ARM/Application/Shoot/Shoot.c#L140-L192), [dm_task.c](MDK-ARM/Application/DM_Motor/dm_task.c#L47-L94) |
| **20** | **底层安全** | **100 ms DBUS 超时失联检测 + CAN 发送临界区保护** | 接收机拔线时 DMA 缓存停留最后一帧导致机器人失控暴走；多任务共享 CAN1/CAN2 时抢占发送邮箱丢帧 | [remote_control.c](Inc/remote_control.c#L98-L108), [CAN_receive.c](MDK-ARM/Application/Can/CAN_receive.c#L231-L260) |

### 云台 Yaw 完整控制链路框图

```mermaid
flowchart LR
    RC["右摇杆 ch0"] --> Expo["无缝死区 + 立方曲线 + LPF"]
    Expo -->|"omega_cmd"| Int["目标角积分 + ±0.2 rad 超前限幅"]
    Expo -->|"1.0 × omega_cmd"| FF["速度前馈汇总 ff_rpm"]
    Gyro["底盘陀螺仪 INS_gyro2"] --> GyroF["滤波 α=0.6 + ±0.05 死区"]
    GyroF -->|"-1.0 × gyro_ff"| FF
    Int -->|"yaw_angle_set"| Err["rad_format 过零误差 + ±0.003 无缝死区"]
    World["yaw_angle_ins = 底盘Yaw + yaw_rel"] -->|"- 反馈"| Err
    Err --> PosPID["位置环 PID (Kp=240, Kd=0.5, 积分分离)"]
    PosPID -->|"pos_out"| SumSpd["speed_set = pos_out + ff_rpm"]
    FF --> SumSpd
    FF -->|"纯开环 ±3rpm 过渡"| FricFF["动摩擦力前馈 (±2500)"]
    SumSpd --> SpdPID["速度环 PID (Kp=320, Ki=0.4)"]
    MotorSpd["6020 实际转速"] -->|"- 反馈"| SpdPID
    SpdPID --> SumCur["raw_cur = PID + fric_ff"]
    FricFF --> SumCur
    SumCur --> Notch["35Hz 二阶陷波器 (Q=1.5)"]
    Notch --> LPF["18Hz 二阶巴特沃斯低通"]
    LPF --> Clamp["±16000 限幅 -> CAN1 0x1FE"]
```

---

## 二、全工程参数与变量逐项字典

### 模块 1：云台 Yaw（[Gimbal_Task.h](MDK-ARM/Application/Gimbal/Gimbal_Task.h) / [Gimbal_Task.c](MDK-ARM/Application/Gimbal/Gimbal_Task.c)）

#### 1.1 PID 与控制宏参数
| 参数名 | 当前值 | 含义与单位 | 用处与调参影响 |
| :--- | :--- | :--- | :--- |
| `GIMBAL_YAW_SPEED_KP` | `320.0f` | 速度环比例系数 (电流/rpm) | 决定内环响应速度与总刚度；过大触发同步带高频啸叫（当前 320 已贴近静音甜点） |
| `GIMBAL_YAW_SPEED_KI` | `0.4f` | 速度环积分系数 | 在 `KP=320` 下转折频率仅 0.2 Hz，补满手推静刚度、压 0 稳态偏置；过大引入相位滞后导致超调回摆 |
| `GIMBAL_YAW_SPEED_KD` | `0.0f` | 速度环微分系数 | 6020 `speed_rpm` 为整数分辨率，开微分易放大噪声，保持 0 |
| `GIMBAL_YAW_SPEED_MAX_OUT` | `16000.0f` | 速度环输出电流上限 | 对应 GM6020 电流模式满量程 `±16384` (±3 A)，留少量余量 |
| `GIMBAL_YAW_SPEED_MAX_IOUT` | `2500.0f` | 速度环积分限幅 | 限制稳态积分最大输出力矩，防止堵转后积分过深 |
| `GIMBAL_YAW_POSITION_KP` | `240.0f` | 位置环比例系数 (rpm/rad) | 决定角度误差到目标转速的增益；越大定位越硬、小陀螺波动越小，过大引发低频回摆 |
| `GIMBAL_YAW_POSITION_KI` | `0.0f` | 位置环积分系数 | 保持 0 防止松手回转（静刚度已交给速度环 `KI` 和摩擦力前馈） |
| `GIMBAL_YAW_POSITION_KD` | `0.5f` | 位置环微分系数 | 提供轻微阻尼，辅助抑制停稳时的微小过冲 |
| `GIMBAL_YAW_POSITION_MAX_OUT` | `300.0f` | 位置环最大输出转速 (rpm) | 限制外环下发给内环的最大纠偏转速 |
| `GIMBAL_YAW_POSITION_MAX_IOUT` | `25.0f` | 位置环积分限幅 (rpm) | 仅在开启 `POSITION_KI` 时生效 |
| `RC_DEADZONE` | `5.0f` | 右摇杆死区 (原始值) | 消除摇杆回中机械虚位，防止静止慢漂 |
| `RC_MAX_VALUE` | `660.0f` | 遥控器单轴满量程 | 用于将摇杆归一化到 `[-1, 1]` |
| `YAW_EXPO_ALPHA` | `0.6f` | 立方手感曲线权重 `[0~1]` | 越大微调越细腻、中后段加速越陡；0 为纯线性 |
| `YAW_MAX_OMEGA` | `10.0f` | 满杆最大角速度 (rad/s) | 决定右摇杆推满时云台最快转速 |
| `YAW_LPF_DT` | `0.001f` | 任务周期 (s) | 1 kHz 控制周期，用于摇杆滤波和角度积分 |
| `YAW_LPF_TAU` | `0.015f` | 摇杆一阶低通时间常数 (s) | 约 15 ms，柔化急推急松时的冲击，避免激起机械震动 |
| `YAW_FRONT_ECD` | `194` | 云台正对车头时的 6020 编码器值 | 标定 `yaw_relatively_angle = 0` 的零点基准 |
| `YAW_ECD_DIR_SIGN` | `1.0f` | 编码器方向符号 (`±1.0f`) | 统一编码器增减方向与 IMU Yaw 正方向（顺时针 ecd 减小填 `1.0f`） |
| `ECD_TO_RAD` | `2π/8192` | 编码器转弧度系数 | 将 0~8191 原始值换算为弧度 |
| `LEAD_LIMIT` | `0.2f` | 推杆目标超前角上限 (rad，约 11.5°) | 防止云台被挡住或追不上时目标角越积越远导致松手反冲 |

#### 1.2 内部前馈/滤波常量（[Gimbal_Task.c](MDK-ARM/Application/Gimbal/Gimbal_Task.c#L235-L338)）
| 常量 / 表达式 | 当前值 | 含义 | 用处 |
| :--- | :--- | :--- | :--- |
| 位置误差无缝死区 | `0.003f` rad (≈0.17°) | 误差减去 0.003 后再送 PID | 消除静止微抖，同时不产生普通死区的边界阶跃 |
| 位置环积分分离阈值 | `0.08f` rad (≈4.6°) | `omega_cmd != 0 \|\| \|err\| > 0.08` 清 `Iout` | 防止转动过程中积分饱和 |
| `gyro_z_filt` 滤波系数 | `0.6f` | 底盘陀螺仪一阶低通系数 | 滤掉底盘高频振动毛刺，同时保持低相位滞后 |
| `gyro_ff` 死区 | `±0.05f` rad/s | 陀螺仪前馈零漂死区 | 防止静止时陀螺仪噪声诱发云台微动 |
| 摇杆 / 陀螺仪前馈系数 | `1.0f` / `-1.0f` | 1:1 速度前馈权重 | 摇杆 1:1 跟随，底盘自转 1:1 反向抵消 |
| `fric_ff` 幅值与过渡带 | `±2500.0f` / `±3.0f rpm` | 纯开环库仑动摩擦力前馈 | 慢推过 3 rpm 立即破静摩擦消除“一格一格”卡顿；小陀螺期间抵消皮带阻力把稳态拖尾压到 `<1°` |
| 陷波滤波器 `b0,b1,b2,a1,a2` | `f0=35Hz, Q=1.5` | 二阶 IIR 陷波系数 (`fs=1000Hz`) | 精准挖掉同步带 28~44 Hz 扭转爆振峰 |
| 低通滤波器 `lb0,lb1,lb2,la1,la2` | `fc=18Hz, Q=0.7071` | 二阶巴特沃斯低通系数 (`fs=1000Hz`) | 0~3 Hz 满增益低滞后，35~50 Hz 衰减 4~8 倍压死高频发声 |

#### 1.3 核心运行时变量（`gimbal_para_t`）
| 变量名 | 类型 | 含义与用处 |
| :--- | :--- | :--- |
| `yaw_relatively_angle` | `fp32` | 云台相对底盘夹角 `[-π, π]` (rad)，同时供底盘无头解算与底盘跟随使用 |
| `yaw_angle_ins` | `fp32` | 合成的云台世界系当前航向角 `rad_format(INS_angle[0] + sign * yaw_rel)` |
| `yaw_angle_set` | `fp32` | 云台世界系目标航向角 (rad)，下电/切模式时自动对齐 `yaw_angle_ins` 防甩头 |
| `yaw_omega_filt` / `yaw_omega_cmd` | `fp32` | 摇杆低通滤波状态 / 当前期望角速度指令 (rad/s) |
| `yaw_cur_filt` | `fp32` | 经陷波 + 18 Hz 低通并限幅后的最终输出电流浮点值 |
| `notch_x1..y2` / `lpf_x1..y2` | `fp32` | 35 Hz 陷波器与 18 Hz 低通滤波器的两拍历史输入/输出状态（下电全清零） |
| `last_mode` | `uint8_t` | 记录上一拍底盘模式，用于检测模式切换瞬间对齐目标角 |
| `tx[10]` | `fp32[10]` | 1 kHz VOFA+ `JustFloat` 10 通道联合遥测缓存 |

---

### 模块 2：底盘 IMU 与姿态解算（[INS_task.c](MDK-ARM/Application/INS/INS_task.c)）

| 参数 / 变量 | 当前值 | 含义与用处 |
| :--- | :--- | :--- |
| `BMI088_BOARD_INSTALL_SPIN_MATRIX` | `{0,0,1; 0,1,0; -1,0,0}` | C 板竖装旋转矩阵，将芯片坐标系绕 Y 轴旋 90° 映射到底盘车体系 |
| `fliter_num[3]` | `{1.92945, -0.93178, 0.00233}` | 加速度计二阶低通滤波器系数，滤除底盘电机机械高频震动 |
| `timing_time` | `0.001f` s | AHRS 积分步长（1 kHz，由 BMI088 Data Ready 中断触发 SPI DMA） |
| `INS_gyro[2]` 门控阈值 | `±0.5f` rad/s | 底盘旋转超过约 5 rpm 时屏蔽加速度计，防止向心加速度骗歪 AHRS |
| `accel_norm_sq` 门控区间 | `[70.0f, 125.0f]` (m²/s⁴) | 对应合加速度 `[8.37, 11.18] m/s²`（偏离 9.81 过多时屏蔽加速度计修正） |
| `INS_angle[0..2]` | `fp32[3]` | 解算出的底盘欧拉角 `[0]=Yaw, [1]=Pitch, [2]=Roll` (rad) |
| `INS_gyro[0..2]` | `fp32[3]` | 旋转校准后的三轴角速度 (rad/s)，`[2]` 用于云台底盘反向前馈 |

---

### 模块 3：达妙双关节折叠抬升与 Pitch（[dm_task.h](MDK-ARM/Application/DM_Motor/dm_task.h) / [dm_task.c](MDK-ARM/Application/DM_Motor/dm_task.c)）

#### 3.1 参数宏
| 参数名 | 当前值 | 含义与单位 | 用处与调参影响 |
| :--- | :--- | :--- | :--- |
| `DM_CTRL_PERIOD_MS` / `DM_CTRL_DT` | `5u` ms / `0.005f` s | 控制周期 (200 Hz) | 斜坡步进与长按计时的基准周期 |
| `DM_LIFT_POS_DOWN` / `DM_LIFT_POS_UP` | `0.0f` / `-1.5707963f` (-π/2) | 下关节 4340 折叠位 / 抬升位 (rad) | 定义底位与顶位目标角 |
| `DM_SYNC_VEL` | `1.20f` rad/s | 上电对齐阶段上关节速度 | `DM_STATE_SYNC_UPPER` 单独调平上关节时的角速度 |
| `DM_LIFT_VEL` | `1.5f` rad/s | 同步折叠/抬升速度 | 走完 π/2 约 **1.05 秒**；越大折叠越快 |
| `DM_4340_POS_MIN` / `MAX` | `-1.60f` / `0.10f` rad | 下关节 4340 软件限位 | 防止指令超程撞击机械死限位 |
| `DM_4310_POS_MIN` / `MAX` | `-0.25f` / `1.95f` rad | 上关节 4310 软件限位 | 已为顶位 `π/2` + `±20°` Pitch 预留空间 |
| `DM_4340_KP` / `KD` / `TFF` | `20.0f` / `2.0f` / `-0.4f` | 下关节 MIT 刚度 / 阻尼 / 重力前馈 (N·m) | `TFF=-0.4` 补偿悬臂重力矩，减轻 `KP` 负担 |
| `DM_4310_KP` / `KD` / `TFF` | `10.0f` / `1.0f` / `0.0f` | 上关节 MIT 刚度 / 阻尼 / 重力前馈 | 觉得上关节偏软时可按比例提高至 `KP=25~35, KD=1.8~2.5` 并补 `TFF` |
| `DM_SYNC_ALIGN_ERR` / `TIMEOUT_MS` | `0.08f` rad / `4000u` ms | 初始对齐完成判定误差 / 超时兜底 | 确认上关节对齐水平后进入默认上位 `DM_STATE_UP` |
| `DM_CH4_HOLD_THRES` / `RELEASE_THRES` / `HOLD_MS` | `-300` / `-50` / `300u` ms | 拨轮负方向长按切换阈值与时长 | 防误触，松手回到 `>-50` 才允许下一次切换 |
| `DM_PITCH_LIMIT_RAD` | `0.3490659f` (±20°) | 右摇杆 Pitch 仰俯限幅 (rad) | 仅在最高处到位后生效 |
| `DM_PITCH_MAX_VEL` / `RESET_VEL` | `0.60f` / `1.20f` rad/s | 手动调 Pitch 速度 / 折叠前低头回正速度 | 保证手动细腻、折叠前快速低头不拖泥带水 |
| `DM_FOLD_PITCH_DOWN_RAD` | `0.25f` rad (≈+14.3°) | 折叠全程主动朝下低头偏置 | 正值为朝下，彻底抵消下降滞后，避免抬头顶限位 |
| `DM_UP_ARRIVE_ERR` / `DOWN_ARRIVE_POS` | `0.08f` / `-0.05f` rad | 到顶解锁 Pitch 误差 / 到底回正位置阈值 | 精确划分“到顶可调”“途中防干涉”“到底回 0° 水平”三个区域 |
| `DM_PITCH_RC_DEADZONE` / `DM_PITCH_DIR` | `20` / `-1.0f` | 右摇杆死区 / 推杆方向符号 | `-1.0f` 匹配当前遥控器上推抬头、下推低头手感 |

#### 3.2 状态机与运行时变量
| 变量名 | 类型 | 含义与用处 |
| :--- | :--- | :--- |
| `dm_lift_state` | `dm_lift_state_e` | 当前状态：`DISABLED`（急停失能）→ `SYNC_UPPER`（水平对齐）→ `UP`（上位，默认）↔ `DOWN`（折叠位） |
| `dm_pitch_offset` | `fp32` | 叠加在上关节水平角 `-pos_4340` 上的 Pitch 偏移角 (rad)；正为低头、负为抬头 |
| `lift_pos_set` / `upper_pos_set` | `fp32` | 下关节 / 上关节斜坡规划的当前目标位置 (rad) |
| `theta` | `fp32` | 实时监控量 `rad_format(pos_4310 + pos_4340)`，理想水平时为 `0` |
| `dm_motor_4310` / `dm_motor_4340` | `motor_t` | 两颗达妙电机的控制配置与反馈数据（`para.pos/vel/tor/Tmos/Tcoil/state`） |

---

### 模块 4：底盘与底盘跟随（[Motor.h](MDK-ARM/Application/FricMotor/Motor.h) / [Motor.c](MDK-ARM/Application/FricMotor/Motor.c)）

| 参数 / 变量 | 当前值 | 含义与用处 |
| :--- | :--- | :--- |
| `R` / `K` | `0.5f` / `15.0f` | 麦轮旋转臂长权重 / 摇杆速度到 3508 目标转速 (rpm) 的比例放大系数 |
| `SHOOT_MOTOR_PID_KP / KI / KD` | `7.5f` / `0.15f` / `1.5f` | 底盘 4 个 M3508 的速度环 PID（变量历史沿用 `SHOOT_MOTOR_*` 命名） |
| `SHOOT_MOTOR_MAX_OUT / MAX_IOUT` | `16384.0f` / `5000.0f` | 底盘 3508 电流输出上限与积分上限 |
| `CHASSIS_FOLLOW_PID_KP / KI / KD` | `450.0f` / `0.8f` / `12.0f` | 左拨杆在下 (`CHASSIS_RECENTER`) 车头对齐云台的角度差 PID |
| `CHASSIS_FOLLOW_MAX_OUT / MAX_IOUT` | `600.0f` / `0.0f` | 跟随最大旋转指令（小陀螺为 `500`）/ 积分限幅（`0.0f` 表示实际纯 PD 生效） |
| `CHASSIS_FOLLOW_DEADZONE` | `0.02f` rad (≈±1.1°) | 对齐无缝死区，消除到位后车体微晃 |
| `CHASSIS_FOLLOW_DIR` | `1.0f` | 跟随转向方向符号 |
| `chassis_para.chassis_mode` | `chassis_mode_e` | 底盘模式：`NO_MOVE`（急停）、`HEADLESS`（左拨杆上）、`NORMAL`（左拨杆中）、`RECENTER`（左拨杆下，底盘跟随） |
| `chassis_para.spin` | `int16_t` | 无头小陀螺自转指令（开小陀螺 `500` ≈ 1 转/秒，关 `0`） |
| `chassis_para.follow_pid` | `pid_type_def` | 底盘跟随 PID 结构体，切离跟随模式或急停时自动 `PID_clear` |

---

### 模块 5：发射机构（[Shoot.h](MDK-ARM/Application/Shoot/Shoot.h) / [Shoot.c](MDK-ARM/Application/Shoot/Shoot.c)）

| 参数 / 变量 | 当前值 | 含义与用处 |
| :--- | :--- | :--- |
| `SHOOT_TASK_PERIOD_MS` | `1u` ms | 发射任务 1 kHz 控制周期 |
| `FRIC_TARGET_RPM` | `1000.0f` rpm | 摩擦轮目标转速（实弹前需按弹速改回 `6000 ~ 9000`） |
| `FRIC_RAMP_STEP_RPM` | `20.0f` rpm/ms | 摩擦轮软启动斜坡步进（20000 rpm/s，9000 rpm 约 0.45 s 启完） |
| `FRIC_M1_DIR` / `FRIC_M2_DIR` | `1.0f` / `-1.0f` | 左右摩擦轮对转方向符号 |
| `FRIC_PID_KP / KI / KD` | `8.0f` / `0.8f` / `0.0f` | 摩擦轮 1 kHz 速度环 PI 参数（`MAX_OUT=16384`, `MAX_IOUT=2000`） |
| `TRIGGER_START_DELAY_MS` | `500u` ms | 摩擦轮启动后延时 0.5 s 再开启拨弹，防止摩擦轮未起速就卡弹 |
| `TRIGGER_TARGET_RPM` / `TRIGGER_DIR` | `1200.0f` / `-1.0f` | 拨弹 3508 目标转速（268:17 + 12 齿 ≈ **15.22 发/秒**）及正转方向 |
| `TRIGGER_PID_KP / KI / KD` | `8.0f` / `0.3f` / `0.0f` | 拨弹 3508 速度环 PI（`MAX_OUT=16000`, `MAX_IOUT=2500`） |
| `TRIGGER_STALL_RPM_THRES` | `150` rpm | 堵转判定转速阈值（`\|speed_rpm\| < 150`） |
| `TRIGGER_STALL_CUR_THRES` | `8000` | 堵转判定电流阈值（`\|cur\| > 8000`，约 9.8 A） |
| `TRIGGER_STALL_TIME_MS` | `250u` ms | 低速+大电流持续满 250 ms 判定卡弹 |
| `TRIGGER_REVERSE_RPM` / `REVERSE_MS` | `1500.0f` / `200u` ms | 自动反转退弹目标转速与持续时长 |
| `TRIGGER_MAX_RETRY` / `CLEAR_RETRY_MS` | `3u` / `500u` ms | 连续退弹超 3 次进入 `LOCKED` 停转保护；正常运行满 500 ms 清零计数 |
| `FRIC_CH5_HOLD_THRES / RELEASE_THRES / HOLD_MS` | `300` / `50` / `500u` ms | 拨轮正方向长按 500 ms 开摩擦轮，松开 `<50` 立即发 0 电流全停 |
| `b_FricStatus` / `b_TriggerStatus` / `e_TriggerState` | 状态变量 | 摩擦轮开关态 / 拨弹运行态 / 拨弹堵转状态机 (`IDLE/RUN/REVERSE/LOCKED`) |
| `f_FricTargetRPM` / `f_TriggerTargetRPM` / `s_TriggerGiveCurrent` / `s_Fric1GiveCurrent` | 遥测导出变量 | 供 `Gimbal_Task` 统一打包发往 VOFA+，避免多任务抢占串口 6 DMA |

---

### 模块 6：遥控器安全与 VOFA+ 遥测（[remote_control.h](Inc/remote_control.h) / [vofa.c](MDK-ARM/Application/vofa/vofa.c)）

| 参数 / 变量 | 当前值 | 含义与用处 |
| :--- | :--- | :--- |
| `RC_LOST_TIMEOUT_MS` | `100u` ms | 超过 100 ms（约 7 帧 DBUS）未收到合法帧，判定失联，全车最高优先级断电流/失能 |
| `RC_CHANNAL_ERROR_VALUE` | `700` | 任一摇杆通道绝对值超 700 或拨杆为 0 时判数据异常并清零置下电 |
| `rc_last_rx_ms` | `uint32_t` | USART3 空闲中断收到合法 18 字节帧时记录的 `HAL_GetTick()` 时间戳 |
| `vofa_tx` (`ch[10]` + `tail[4]`) | 44 字节 / 帧 | `JustFloat` 帧结构，末尾固定 `{0x00, 0x00, 0x80, 0x7F}`；发送前检查 `huart6.gState == HAL_UART_STATE_READY` 防 DMA 覆盖 |
| `tx[0..9]` 通道映射 | 10 路 float | `0..2`: Yaw 目标/实际/`pos_out`；`3..5`: 拨弹目标/实际/电流；`6..9`: 摩擦轮1目标/轮1实际/轮2实际/轮1电流 |

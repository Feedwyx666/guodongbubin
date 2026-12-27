# 双 C 板电控全链路缺陷排查与修复说明 (`FIX_REPORT.md`)

> 分支：`fix/control-and-dual-board-defects`（基于 `main @ 3e67ae7`）  
> 覆盖范围：**底盘 C 板 (`chassis/`) + 云台 C 板 (`gimbal/`)** 全栈控制、通信并发、RTOS 实时调度、惯导解算与安全联锁。

---

## 一、修复问题总览清单（共 7 大模块 32 项缺陷）

### 1. 遥控接收与内存安全（DR16 / DBUS）
- [x] **[高危内存越界]** 云台板 `rc_ctrl` 原为单结构体而非双缓冲数组 `rc_ctrl[2]`，`USART3_IRQHandler` 每 14 ms 执行 `memcpy(&rc_ctrl[LAST], &rc_ctrl[TEMP], sizeof(RC_ctrl_t))` 越界覆写 `.bss` 段相邻全局变量 82 字节（已修复为 `RC_ctrl_t rc_ctrl[2]`）。
- [x] **[上电假在线]** `rc_last_rx_ms` 初值为 `0`，在 `HAL_GetTick() < 100 ms` 窗口内 `rc_is_lost()` 误判为“遥控在线”，已增加 `rc_last_rx_ms == 0` 守卫。
- [x] **[拨轮未掩码/未校验 + 偏移污染]** `ch[4]` 原先缺少 `& 0x07FF` 11 位掩码和 `RC_CHANNAL_ERROR_VALUE` 合法性检查，拨杆 `s[0]/s[1]` 缺少 `{1,2,3}` 合法态校验；且在校验与拷贝 `LAST` 前未先减去 `1024`，导致错误帧或 `LAST` 帧残留 `+1024` 偏移。现已统一在解包阶段立即减 `1024`、全通道校验通过后才调用 `rc_mark_alive()`。
- [x] **[摇杆死区不对称]** `RC_rocker_drift_resolution()` 原仅对 `ch[3]` 做零漂死区，现已补齐 `ch[2]` 对称死区。

### 2. 双板 CAN 并发安全、原子快照与在线心跳
- [x] **[CAN 发送非可重入与邮箱满丢帧]** 双板 `CAN_receive.c` 与 `dm4310_drv.c` 原先共用全局 `static CAN_TxHeaderTypeDef` / `static uint8_t send_data[8]` 且无并发互斥，多任务（`1 kHz` 惯导/云台/底盘/摩擦轮 + `200 Hz` 达妙/遥控帧）抢占时存在帧头与载荷互相覆盖风险，且 3 个发送邮箱瞬时满时直接丢帧。现统一改为**栈局部帧头与缓冲区 + ~100 µs 空闲邮箱等待 + `PRIMASK` 临界区** (`can_tx_safe()` / `canx_send_data()`)。
- [x] **[`-O3` 寄存器缓存与跨字段撕裂读取]** Keil 工程开启 `<Optim>4</Optim>` (`-O3`)，底盘 `CAN2` 中断异步更新 `gimbal_board_rx` 时，原先非 `volatile` 指针直读会导致寄存器缓存及 `gimbal_yaw` / `gimbal_gyro_z` 新旧帧撕裂。现将 `gimbal_board_rx` 声明为 `volatile` 并提供关中断原子快照接口 `get_gimbal_board_rx_snapshot()`。
- [x] **[双板 `0x302` 滚动序号 `seq` 冻结检测]** 底盘原仅保存 `seq` 未校验其递增，现新增连续多帧 `seq` 卡死判定，识别云台任务死锁或重发旧帧。
- [x] **[电机反馈缺少在线心跳]** 双板 `motor_measure_t` 新增 `last_rx_ms` 时间戳与 `motor_is_online()` 接口；达妙 `motor_t` 新增 `last_rx_ms` 与 `dm4310_is_online()` 接口。
- [x] **[双板协议扩展达妙折叠状态位]** `0x302` `flags` 新增 `UP_FLAG_DM_FOLDED_BIT (bit7)`，向底盘实时同步达妙双关节是否处于折叠/过渡大惯量姿态。

### 3. FreeRTOS 实时调度与事件驱动双板链路
- [x] **[任务优先级倒置与空转任务抢占]** 原双板大量活跃任务同处 `osPriorityNormal` / `osPriorityAboveNormal`，且未用测试任务（如 `ChassisTest`、`Servo_Task` 等）优先级过高或高频轮询。现按控制带宽严格分层：
  - `INS_task`：`osPriorityRealtime`（栈 `512 Words`，最高优先级保证 `1 kHz` SPI DMA 姿态积分零抖动）
  - `Gimbal_Task`：`osPriorityHigh`（底盘栈 `512` / 云台栈 `256`）
  - `Motor_Task` / `DM_Motor_Task`：`osPriorityAboveNormal`
  - `Shoot_Task`：`osPriorityNormal`
  - 休眠/占位任务：统一降为 `osPriorityLow` + `osDelay(100)`
- [x] **[`0x301` 跨任务异步轮询相位抖动]** 原云台 `Gimbal_Task` 以不精准的 `osDelay(1)` 异步轮询 `INS_task` 全局数组发送 `0x301`，存在撕裂读取与 0~2 ms 抖动。现改为由云台 `INS_task` 解算完四元数与世界系角速度后**同拍事件驱动直发 `0x301`**；云台 `Gimbal_Task` 改为 `osDelayUntil(5 ms)` 专职 `200 Hz` 发送 `0x302`。
- [x] **[全控制回路切换 `osDelayUntil`]** 底盘 `Gimbal_Task (1 ms)`、`Motor_Task (1 ms)`、`Shoot_Task (1 ms)` 与云台 `Shoot_Task (1 ms)`、`Gimbal_Task (5 ms)`、`DM_Motor_Task (5 ms)` 全部由相对延时 `osDelay` 改为绝对周期 `osDelayUntil`，消除任务执行耗时引起的采样周期漂移与数字滤波器频点偏移。

### 4. 双板 BMI088 惯导、恒温与世界系角速度解算
- [x] **[恒温目标 60°C 过高 + PWM 负值下溢满占空比加热 Bug]** 原 `TEMPERATURE_PID_KP = 1600` 配合 `60°C` 目标温不仅升温慢、热应力大，更严重的是当温度超过目标温导致 `imu_temp_pid.out < 0` 时，原强转 `(uint16_t)imu_temp_pid.out` 会整数下溢为 `65535`（满功率继续加热导致热失控！）。现将双板恒温目标统一降至 **`40.0°C`**，并在 `imu_temp_pid.out < 0.0f` 时严格钳位为 `0` 后再转 `uint16_t`。
- [x] **[陀螺仪开机校准无静止门控]** 原开机校准在机器人被触碰或晃动时照常累加，会把运动角速度当作零偏写入 `gyro_offset`。现加入三轴角速度幅值阈值 (`0.15 rad/s`) 与加速度模长窗口 (`7.5 ~ 12.0 m/s²`) 门控，晃动时自动清零重采，并设 `10 s` 兜底超时防死锁。
- [x] **[机体 Z 轴角速度误当世界系航向角速度]** 当达妙抬头/低头（Pitch 达 `±20°`）或车体倾斜时，云台板机体 `INS_gyro[2]` 混入 Pitch/Roll 分量且丢失 $\cos(\text{pitch})$ 投影，不再等于世界系竖直轴（重力反方向）旋转角速度。现利用当前姿态四元数 $q = [q_0, q_1, q_2, q_3]$ 精确旋转机体系角速度至世界系 Z 轴：
  $$\omega_{\text{world},z} = 2(q_1 q_3 - q_0 q_2)\omega_x + 2(q_2 q_3 + q_0 q_1)\omega_y + (q_0^2 - q_1^2 - q_2^2 + q_3^2)\omega_z$$
  由 `0x301` 下发底盘作为 Yaw 闭环真实世界系角速度反馈。
- [x] **[高机动向心加速度污染 AHRS 重力修正]** 小陀螺高速旋转或急加减速时，水平向心/平移线加速度会使 `AHRS_update` 误判重力方向引起姿态倾斜与航向耦合漂移。现对加速度模长偏离 `1g` 超过 `±1.8 m/s²` 的高机动帧临时置零加速度观测向量，纯靠陀螺仪四元数积分渡过机动段。

### 5. 底盘 Yaw GM6020 云台闭环控制（核心聚焦）
- [x] **[纯 PD + 摩擦前馈死区导致约 `3.15°` 稳态静差]** 原位置环 `KI = 0`、速度环 `KI = 0`，且当松手微误差使 `0.20 * Kp * err < 3 rpm`（即 $|e| < 0.055\,\text{rad} \approx 3.15^\circ$）时摩擦力前馈线性衰减不足以破除同步带+滑环静摩擦，产生最大约 `3°` 的指向静差。现设计**细调区抗饱和积分**（`POSITION_KI = 0.12f`、`MAX_IOUT = 15.0f rpm`，仅在 `yaw_omega_cmd == 0` 且 $|e| < 0.08\,\text{rad}$ 时积分，推杆或大角度调头时按 `0.9x` 平滑泄放），既彻底消除静摩擦死区静差，又绝不在大角度转向时产生积分超调。
- [x] **[位置环离散误差微分冲击与跨 `±π` 毛刺]** 原位置环 `PID_calc` 对设定角与反馈角之差做 `1 kHz` 离散差分，推杆变化或误差穿过死区边界时会放大高频毛刺。现改为松手锁角时直接以云台连续浮点世界系角速度施加无冲击速率阻尼：`-GIMBAL_YAW_POSITION_KD * yaw_world_gyro_rads`。
- [x] **[前馈被 18 Hz 低通拖慢约 `12 ms` 相位]** 原控制环将开环库仑摩擦力前馈 `fric_ff` 与反馈 PID 电流相加后一起送入 `18 Hz` 二阶巴特沃斯低通，导致小陀螺切入或起手推杆瞬间前馈被延迟约 `12 ms`。现重构滤波拓扑为：**反馈 `pid_cur` 单独过 `18 Hz` 低通 → 与零滞后 `fric_ff` 求和 → 总输出统一过 `35 Hz` 二阶陷波器**（既消除前馈滞后，又防止前馈快边沿拨响 `35 Hz` 同步带谐振峰）。
- [x] **[活跃模式切换云台顿挫]** 原 `mode != last_mode` 在普通模式、无头模式、底盘跟随模式之间切换时都会强制把 `yaw_angle_set` 重置为当前 `yaw_angle_ins`，吃掉正在跟踪的超前角造成手感跳变。现改为**仅从 `CHASSIS_NO_MOVE` 下电态唤醒时重锁目标角**，活跃模式间切换完全无感衔接。
- [x] **[电机/双板 IMU 方向符号耦合]** 原代码混用 `YAW_ECD_DIR_SIGN` 与 `GIMBAL_IMU_YAW_SIGN`，翻转 `YAW_ECD_DIR_SIGN` 会同时反转编码器相对角但破坏电流正反馈极性。现彻底解耦为三个独立物理宏：`YAW_ECD_DIR_SIGN`（6020 电机电流与编码器方向）、`GIMBAL_IMU_YAW_SIGN`（云台 IMU 航向极性）、`CHASSIS_IMU_YAW_SIGN`（底盘陀螺仪前馈极性），控制环内部统一在世界逆时针正坐标系运算，最后一步乘 `YAW_ECD_DIR_SIGN` 输出电机电流。
- [x] **[底盘陀螺仪硬死区阶跃与局部 `static` 状态残留]** 原 `chassis_gyro_z_filt` 为函数内局部 `static`（`gimbal_disable()` 无法清零）且 `±0.05 rad/s` 采用硬截断死区（跨阈值瞬间突变 `400+` 电流）。现移入 `gimbal_para_t` 随下电清零，并改为连续无缝死区。
- [x] **[达妙折叠态大转动惯量自适应增益]** 当 `up->dm_folded == 1`（达妙折叠或升降过渡期，负载离转轴更远、Yaw 转动惯量增大、同步带谐振频率下移）时，自动按 `GIMBAL_YAW_FOLD_GAIN_SCALE (0.85f)` 缩放速度环反馈增益，兼顾抬升态高刚度与折叠态稳定裕度。
- [x] **[双板 IMU 未就绪保护与同拍 VOFA 遥测]** 安全条件补齐底盘自身 `!get_INS_cali_done()` 检查；并将 `vofa_transmit(tx)` 移至控制环计算之后，消除目标与反馈波形的 `1 ms` 错位。
- [x] **[通用 PID 控制器抗积分饱和与测量微分扩展]** 双板 `pid.c` 清理为标准 UTF-8，修复原无条件积分累加，加入输出饱和同向禁积（Conditional Anti-Windup）及带一阶低通的测量值微分接口 `PID_calc_meas_d()`。

### 6. 底盘麦轮运动学、功率限幅与拨弹/摩擦轮联锁
- [x] **[无头模式 `atan2f + sqrtf` 冗余高开销与象限翻转 Bug]** 原 `Motor.c` 用 `sqrtf` + `atan2f` + `sinf/cosf` 做极坐标变换，存在 `beta > 3π/2` 错误翻转分支且零点触发 `atan2f(0, 0)`。现直接用标准二维正交旋转矩阵（100% 沿用原已验证的坐标轴符号约定）：
  $$v_{x,\text{body}} = f_x \cos\theta_{\text{rel}} + f_y \sin\theta_{\text{rel}}, \qquad v_{y,\text{body}} = f_x \sin\theta_{\text{rel}} - f_y \cos\theta_{\text{rel}}$$
- [x] **[小陀螺叠满杆平移时单轮饱和偏航（失真跑偏）]** 原四轮目标转速独立限幅或超 `M3508` 空载极速（`~9000 rpm`），小陀螺旋转叠加高速平移时部分车轮饱和会导致平移方向歪斜。现加入**四轮等比例防饱和缩放 (`CHASSIS_WHEEL_MAX_RPM = 8500 rpm`)**，保持合成运动矢量方向严格不变。
- [x] **[平移/旋转加速度斜坡 + 四轮总电流预算限幅]** 新增 `CHASSIS_VX_STEP / VY_STEP / WZ_STEP` 斜坡平滑防打滑冲击，以及四轮电流绝对值总和等比例限幅 (`CHASSIS_TOTAL_CURRENT_LIMIT = 40000`) 防急加速拉垮电池母线导致 C 板重启。
- [x] **[Yaw 6020 掉线回退保护与底盘跟随去微分冲击]** 当 `0x205` Yaw 电机掉线导致 `yaw_relatively_angle` 冻结时，无头模式与底盘跟随自动安全退化为车体系普通平移并停转自旋；`CHASSIS_RECENTER` 改用 `PID_calc_meas_d()` 对相对角测量值微分并收紧 `MAX_IOUT = 45.0f`。
- [x] **[开机阻塞 3.5 s 音乐 + `TIM4_CH3` 未启动 PWM]** 双板 `Shoot.c` 原在进入主循环前阻塞播放 3.5 s 开机音乐，期间电机失去持续 `0` 电流帧守护，且漏调 `HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_3)`。现改为 **`1 ms` 非阻塞状态机 `Buzzer_Music_Tick_1ms()`** 并补齐 PWM 启动。
- [x] **[云台摩擦轮热重启反向急刹、可选掉速联锁与底盘拨弹看门狗]**
  - 双板 `FRIC_TARGET_RPM` 保持 **`1000.0f rpm`**（可按需调高），`FRIC_READY_DELAY_MS = 500 ms`；
  - 摩擦轮松手滑行期间再次长按开启时，自动捕捉当前实测滑行转速作为斜坡起点（热重启转速衔接），消除从 `0` 起步引起的 `-16384` 反向急刹电流冲击；
  - 预留可选宏 `FRIC_SPEED_CHECK_ENABLE`（默认 `0` 关闭，按 500 ms 延时放行拨弹、不做掉速切断；若后续需要卡弹停转联锁可置 `1` 开启）；
  - 底盘 `Shoot_Task` 新增拨弹电机 `0x206` 在线看门狗，掉线时清零积分与堵转计时，防止静止旧值误触发 `TRIGGER_STATE_LOCKED` 或重连瞬间满电流暴冲。

### 7. 达妙双关节 (`DM-J4310` + `DM-J4340`) 升降与自稳控制
- [x] **[高危启动时序冲突：达妙 0.52 s 抬升破坏云台 IMU 0.2~1.7 s 静止零偏校准]** 原 `DM_Motor_Task` 上电 `520 ms` 即自动使能抬升云台，而此时云台 `INS_task` 正在采集 `1.5 s` 静止陀螺仪零偏，关节运动角速度被直接写进 `gyro_offset` 导致云台 Yaw 持续漂移！现强制互锁：**`DM_STATE_DISABLED` 必须等待 `get_INS_cali_done() == 1` 且双达妙电机均已上电在线回传真实绝对位置后才允许使能进入 `DM_STATE_SYNC_UPPER`**（同时彻底解决 24V 晚于逻辑电上电时设定角锁为 `0` 导致的首帧猛甩）。
- [x] **[高位急停/断联瞬间掉电自由落体砸击]** 新增 `DM_STATE_DAMPING_STOP` 急停过渡态：运行中拨急停或遥控断联时，先以纯被动粘滞阻尼 (`KP = 0, vel = 0, torq = 0, KD = 3.5 / 2.0`) 制动缓降 `600 ms` 吸收重力势能，随后再发 `dm4310_disable()` 完全失能。
- [x] **[4310 与 4340 MIT 量程解耦 + 在线/故障/丢使能帧自动恢复]** `motor_t` 新增独立 `motor_limit_t` 与 `mit_ctrl_motor()`，通过 `DM_4310_*` 与 `DM_4340_*` 宏独立配置量程；运行态实时监控 `dm4310_is_online()` 与 `para.state`（遇 `>=0x08` 过压/欠压/过流等故障或 `==0x00` 丢使能帧时，自动锚定当前角度、分频清错重使能并平滑回退 `DM_STATE_SYNC_UPPER`）。
- [x] **[二连杆余弦重力补偿 + 下关节速度低通前馈]** 原恒定重力前馈 `DM_4340_TFF = -0.4f` 在抬升至竖直位 (`-π/2`，重力力臂为 0) 时仍施加反向偏置力矩推向硬限位；现改为精确二连杆余弦重力模型 $\tau_{4340} = \tau_{4340,0}\cos(q_1) + \tau_{4310,0}\cos(q_1+q_2)$。同时对下关节 12-bit 反馈角速度做一阶低通 (`α = 0.35`) 后再前馈至上关节，消除量化噪声抖动。
- [x] **[Pitch IMU 自稳代数环缺陷修复]** 原预留自稳采用纯比例 `imu_corr = Kp * (offset - ins_pitch)`，因 `ins_pitch` 本身包含 `imu_corr` 构成无记忆代数环，稳态残留 $\frac{1}{1+K_p} = 62.5\%$ 坡度误差且 $K_p \ge 1$ 发散。现改为带无缝死区与抗饱和限幅的**闭环积分纠偏控制器** (`DM_PITCH_IMU_KI = 2.5f`)，退出最高位时平滑斜坡归零。

---

## 二、修改文件清单

| 所属板卡 | 文件路径 | 主要改动内容 |
| :--- | :--- | :--- |
| **云台板** | `gimbal/Inc/remote_control.h` / `remote_control.c` | 修复 `rc_ctrl[2]` 82B 内存越界、开机假在线、`ch[4]` 掩码/校验、全通道偏移统一处理与对称死区 |
| **底盘板** | `chassis/Inc/remote_control.c` | 同步开机假在线修复、`ch[4]` 掩码/校验、偏移前置与 `ch[2]` 对称死区 |
| **双板** | `chassis/.../Can/CAN_receive.h` / `CAN_receive.c`<br>`gimbal/.../Can/CAN_receive.h` / `CAN_receive.c` | 栈局部可重入安全发送 `can_tx_safe`、空闲邮箱等待、电机在线心跳、`volatile` + 原子快照、`seq` 冻结检测、`UP_FLAG_DM_FOLDED_BIT` |
| **双板** | `chassis/Src/freertos.c` / `gimbal/Src/freertos.c` | 重排实时任务优先级与栈大小（`INS > Gimbal > Motor/DM > Shoot > 休眠任务`） |
| **双板** | `gimbal/.../INS/INS_task.h` / `INS_task.c`<br>`chassis/.../INS/INS_task.h` / `INS_task.c` | `40°C` 恒温与负 PWM 防下溢、静止门控零漂校准、高机动加速度门控、四元数世界系 Z 轴角速度投影、云台 `1 kHz` 事件驱动直发 `0x301` |
| **云台板** | `gimbal/.../Gimbal/Gimbal_Task.c` | 精简为 `200 Hz` `osDelayUntil(5 ms)` 专职发送 `0x302`（含 `UP_FLAG_DM_FOLDED_BIT`） |
| **双板** | `chassis/components/controller/pid.h` / `pid.c`<br>`gimbal/components/controller/pid.h` / `pid.c` | UTF-8 规范化、输出饱和条件抗积分饱和、带低通的测量值微分 `PID_calc_meas_d()` |
| **底盘板** | `chassis/.../Gimbal/Gimbal_Task.h` / `Gimbal_Task.c` | 原子快照、双板 IMU 就绪联锁、细调区抗饱和积分、世界系陀螺直接速率阻尼、反馈低通与前馈陷波解耦、活跃模式无感切换、三向符号解耦、折叠态增益缩放、同拍 VOFA 遥测、`osDelayUntil(1 ms)` |
| **底盘板** | `chassis/.../FricMotor/Motor.h` / `Motor.c` | 正交旋转矩阵无头解算、四轮 `8500 rpm` 等比例防饱和、速度斜坡、`40000` 总电流限幅、6020 掉线回退、底盘跟随测量微分、`osDelayUntil(1 ms)` |
| **云台板** | `gimbal/.../Shoot/Shoot.h` / `Shoot.c` | 保持 `1000 rpm` 目标转速、非阻塞提示音 + `TIM4_CH3` PWM 启动、滑行热重启转速衔接、预留可选 `FRIC_SPEED_CHECK_ENABLE` 掉速联锁（默认关）、`osDelayUntil(1 ms)` |
| **底盘板** | `chassis/.../Shoot/Shoot.h` / `Shoot.c` | 非阻塞提示音、原子快照、拨弹电机在线看门狗、`osDelayUntil(1 ms)` |
| **双板** | `gimbal/.../DM_Motor/dm4310_drv.h` / `dm4310_drv.c`<br>`chassis/.../DM_Motor/dm4310_drv.h` / `dm4310_drv.c` | UTF-8 规范化、可重入 `canx_send_data` + 邮箱等待、单电机独立量程 `motor_limit_t` / `mit_ctrl_motor()`、在线心跳 `dm4310_is_online()` |
| **双板** | `gimbal/.../DM_Motor/dm_task.h` / `dm_task.c`<br>`chassis/.../DM_Motor/dm_task.h` | IMU 校准完成与双电机在线启动互锁、`DM_STATE_DAMPING_STOP` 急停纯阻尼缓降、运行态故障/丢使能帧自动恢复、二连杆余弦重力补偿、速度前馈低通、闭环积分 Pitch 自稳、`osDelayUntil(5 ms)` |

---

## 三、上车联调与验证建议

1. **上电静止校准观察（前 `2 s`）**：
   - 上电后保持车体静止约 `1.7 s`，此时非阻塞开机音乐正常响起，**达妙双关节与 Yaw 云台会自动等待双板 BMI088 静止零偏校准全部完成后**（VOFA `tx[9] >= 10`），达妙才平滑对齐并抬升至 `-π/2`，Yaw 6020 才切入闭环锁角。
2. **三向极性一次性核对（`chassis/MDK-ARM/Application/Gimbal/Gimbal_Task.h`）**：
   - 若三者已按当前默认 `1.0f` 正常工作则无需改动；若更换安装方向：
     - `GIMBAL_IMU_YAW_SIGN`：手逆时针转云台，VOFA `tx[6]` 应增大；
     - `YAW_ECD_DIR_SIGN`：车头不动手逆时针转云台，VOFA `tx[7]` 应增大；
     - `CHASSIS_IMU_YAW_SIGN`：逆时针转底盘，VOFA `tx[8]` 应为正。
3. **达妙 4340 量程核对（`gimbal/MDK-ARM/Application/DM_Motor/dm_task.h`）**：
   - `DM_4340_P_MAX / V_MAX / T_MAX` 默认保持与当前实车一致的 `12.5 / 30.0 / 10.0`；若后续用达妙上位机将 4340 Flash 内的 `T_MAX` 改回出厂 `28.0 N·m`，同步将 `DM_4340_T_MAX` 改为 `28.0f` 即可，不影响 4310。
4. **急停缓降与发射联锁测试**：
   - 云台在最高位时将右拨杆拨至下档（急停），确认达妙关节呈粘滞阻尼缓慢下落，600 ms 后完全失能可手掰；
   - 长按左拨轮正向 `>300` 满 `0.5 s` 启动摩擦轮（默认 `1000 rpm`），运行满 `0.5 s` 后底盘拨弹自动启动（默认不开启掉速切断）。

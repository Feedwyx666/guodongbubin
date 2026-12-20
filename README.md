# 果冻步兵 (guodongbubin) 电控固件

基于 **RoboMaster 开发板 C 型 (STM32F407IGH6)** 的步兵机器人下位机工程，采用 **STM32CubeMX + HAL + FreeRTOS** 架构，使用 **Keil MDK-ARM** 编译开发。

## 硬件架构

- **主控安装**：C 板竖直安装于底盘（`INS_task` 内已配置 BMI088 竖装旋转矩阵）。
- **底盘**：4 × DJI M3508（麦克纳姆轮），支持断电保护、普通移动、无头模式及小陀螺。
- **云台 Yaw**：DJI GM6020（1:1 传动），融合底盘 IMU 与电机编码器合成世界系 Yaw 角，采用摇杆无缝死区 + 立方手感曲线 + 一阶低通滤波 + 串级双环与前馈控制。
- **云台升降与 Pitch**：达妙双关节串联机构（下关节 `DM-J4340-2EC` 负责抬升，上关节 `DM-J4310-2EC` 负责 Pitch 俯仰与水平联动）。
- **遥控器**：DT7 / DR16（DBUS / USART3 DMA 接收）。

## CAN 总线分配 (1 Mbps)

| 总线 | 设备 | 控制帧 ID | 反馈帧 ID |
| :--- | :--- | :--- | :--- |
| **CAN1** | 底盘 M3508 × 4 | `0x200` | `0x201 ~ 0x204` |
| **CAN1** | 云台 Yaw GM6020 | `0x1FF` (电压) / `0x1FE` (电流) | `0x205` |
| **CAN2** | 上关节 DM-J4310-2EC | `CAN_ID = 0x01` (+ 模式偏移) | `MST_ID = 0x11` |
| **CAN2** | 下关节 DM-J4340-2EC | `CAN_ID = 0x02` (+ 模式偏移) | `MST_ID = 0x12` |

## 主要目录与任务

- `MDK-ARM/Application/FricMotor/`：`Motor_Task` —— 底盘模式切换、麦轮解算与速度环控制
- `MDK-ARM/Application/Gimbal/`：`Gimbal_Task` —— 云台 Yaw 世界系闭环控制
- `MDK-ARM/Application/DM_Motor/`：`DM_Motor_Task` —— 达妙 4310 / 4340 驱动与双关节控制
- `MDK-ARM/Application/INS/`：`INS_task` —— BMI088 陀螺仪/加速度计姿态解算
- `MDK-ARM/Application/Can/`：CAN1 / CAN2 中断接收与发送封装
- `MDK-ARM/Application/Shoot/`：`Shoot_Task` —— 发射控制与开机提示音

## 编译与烧录

1. 使用 **Keil MDK-ARM (V5)** 打开 `MDK-ARM/chassis_task.uvprojx`。
2. 编译工程并通过 ST-Link / CMSIS-DAP 下载至 C 板。

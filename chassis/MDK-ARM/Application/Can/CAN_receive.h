/**
  ****************************(C) COPYRIGHT 2019 DJI****************************
  * @file       can_receive.c/h
  * @brief      there is CAN interrupt function  to receive motor data,
  *             and CAN send function to send motor current to control motor.
  *             这里是CAN中断接收函数，接收电机数据,CAN发送函数发送电机电流控制电机.
  * @note       
  * @history
  *  Version    Date            Author          Modification
  *  V1.0.0     Dec-26-2018     RM              1. done
  *  V1.1.0     Nov-11-2019     RM              1. support hal lib
  *
  @verbatim
  ==============================================================================

  ==============================================================================
  @endverbatim
  ****************************(C) COPYRIGHT 2019 DJI****************************
  */

#ifndef CAN_RECEIVE_H
#define CAN_RECEIVE_H

#include "struct_typedef.h"
#include <stdbool.h>

#define CHASSIS_CAN	hcan1
#define STEER_CAN	hcan2
#define GIMBAL_CAN	hcan1
#define SHOOT_CAN	hcan2
#define TRIGGER_CAN	hcan1
#define BOARD_COMM_CAN hcan2

#define CAN_G431_TX_ID 0x500

/* 双板通信帧 ID（底盘 CAN2 <-> 云台 CAN1） */
#define CAN_UP_TO_DOWN_IMU_ID   0x301   // 云台->底盘 1kHz: float gimbal_yaw + float gimbal_world_gyro_z
#define CAN_UP_TO_DOWN_RC_ID    0x302   // 云台->底盘 200Hz: 云台状态标志 (imu_ready/fric_ready/dm_folded) + 心跳 seq
#define CAN_DOWN_TO_UP_RC_ID    0x303   // 底盘->云台 200Hz: 底盘本地 DR16 转发 (ch1, ch4, flags[safe_stop/s0/s1], seq)

/* 0x302 (云台->底盘) flags 位定义 */
#define UP_FLAG_SAFE_STOP_BIT   (1u << 0)  // 1: 云台端急停回显
#define UP_FLAG_S0_SHIFT        1u         // 2bit: 保留/回显 s[0]
#define UP_FLAG_S1_SHIFT        3u         // 2bit: 保留/回显 s[1]
#define UP_FLAG_IMU_READY_BIT   (1u << 5)  // 1: 云台惯导零漂校准完成
#define UP_FLAG_FRIC_READY_BIT  (1u << 6)  // 1: 云台摩擦轮启动就绪，允许底盘拨弹
#define UP_FLAG_DM_FOLDED_BIT   (1u << 7)  // 1: 达妙处于折叠/升降过渡态（非顶位锁定），用于云台惯量增益调度

/* 0x303 (底盘->云台) flags 位定义 */
#define DOWN_FLAG_SAFE_STOP_BIT (1u << 0)  // 1: 底盘本地遥控失联/数据异常/右拨杆急停
#define DOWN_FLAG_S0_SHIFT      1u         // 2bit: 右拨杆 s[0] (上=自瞄, 中=手动, 下=急停)
#define DOWN_FLAG_S1_SHIFT      3u         // 2bit: 左拨杆 s[1] (上=无头+小陀螺, 中=无头, 下=底盘跟随)

#define BOARD_RC_TIMEOUT_MS     200u    // 超过 200ms 未收到有效云台 0x302 判双板断联
#define BOARD_IMU_TIMEOUT_MS    100u    // 超过 100ms 未收到云台 0x301 判云台惯导断联
#define MOTOR_OFFLINE_TIMEOUT_MS 100u   // CAN 电机反馈超时判离线阈值 (ms)

/* 自瞄视觉通信 CAN 协议（与 sp_vision_25 cboard.cpp 一致，底盘 CAN2 同步直收 0x0FF） */
#define VISION_CAN                  hcan2
#define CAN_VISION_CMD_ID           0x0FF   // 视觉 NUC -> 下位机: control, shoot, yaw, pitch, horizon_distance
#define CAN_VISION_FEED_ID          0x101   // 云台 -> 视觉 NUC: bullet_speed, mode, shoot_mode, ft_angle (底盘顺带监听供波形显示)
#define VISION_OFFLINE_TIMEOUT_MS   200u    // 超过 200ms 未收到 0x0FF 判视觉离线并强制退出接管

typedef struct
{
    uint8_t  control;           // 1=视觉有目标请求接管云台, 0=无目标
    uint8_t  shoot;             // 1=视觉建议自动开火
    fp32     yaw;               // 目标世界系 Yaw 角 (rad)
    fp32     pitch;             // 目标世界系 Pitch 角 (rad)
    fp32     horizon_distance;  // 目标水平距离 (m)
    uint32_t last_rx_ms;        // 最近一次收到 0x0FF 的时刻 (ms)
} vision_cmd_t;

typedef struct
{
    fp32     gimbal_yaw;       // 云台世界系绝对航向角 (rad)
    fp32     gimbal_gyro_z;    // 云台世界系 Z 轴角速度 (rad/s，已按姿态四元数投影至世界竖直轴)
    int16_t  ch0;              // 右摇杆横向 (Yaw)
    int16_t  ch2;              // 左摇杆横向
    int16_t  ch3;              // 左摇杆纵向
    uint8_t  s0;               // 右拨杆
    uint8_t  s1;               // 左拨杆
    uint8_t  safe_stop;        // 1: 云台端急停或遥控失联
    uint8_t  imu_ready;        // 1: 云台惯导零漂校准完成
    uint8_t  fric_ready;       // 1: 云台摩擦轮已达速就绪，允许拨弹
    uint8_t  dm_folded;        // 1: 达妙处于折叠或升降途中（非顶位）
    uint8_t  seq;              // 心跳序号
    fp32     reported_bullet_speed; // 云台经 0x101 上报给视觉的实时弹速 (m/s)
    uint32_t last_imu_rx_ms;   // 最近一次收到 0x301 的时刻 (ms)
    uint32_t last_rc_rx_ms;    // 最近一次收到有效心跳 0x302 的时刻 (ms)
} gimbal_board_rx_t;

/* CAN send and receive ID */
typedef enum
{

    CAN_CHASSIS_ALL_ID = 0x200,	//CAN1
    CAN_3508_M1_ID = 0x201,
    CAN_3508_M2_ID = 0x202,
    CAN_3508_M3_ID = 0x203,
    CAN_3508_M4_ID = 0x204,
	
	CAN_GIMBAL_ALL_ID = 0x1FE,	//CAN1 (6020 电流模式 ID 1~4)
	CAN_TRIGGER_ALL_ID = 0x1FF,	//CAN1 (2006/3508 ID 5~8，拨弹电机为 ID 6)
	CAN_GIMBAL_M1_ID = 0x205,
	CAN_GIMBAL_M2_ID = 0x206,	//CAN1 ID 6 拨弹电机反馈
	
	
	CAN_SHOOT_ALL_ID = 0x200,	//CAN2
	CAN_TRIGGER_ID = 0x201,
	CAN_FRIC_LEFT = 0x202,
	CAN_FRIC_RIGHT = 0x203,
	
    CAN_STEER_ALL_ID = 0x1FF,	//CAN2
    CAN_STEER_M1_ID = 0x205,
    CAN_STEER_M2_ID = 0x206,
    CAN_STEER_M3_ID = 0x207,
	CAN_STEER_M4_ID = 0x208,
	
	
	
} can_msg_id_e;

//rm motor data
typedef struct
{
    uint16_t ecd;
    int16_t speed_rpm;
    int16_t given_current;
    uint8_t temperate;
    int16_t last_ecd;
    uint32_t last_rx_ms;
} motor_measure_t;


/**
  * @brief          send control current of motor (0x205, 0x206, 0x207, 0x208)
  * @param[in]      yaw: (0x205) 6020 motor control current, range [-30000,30000] 
  * @param[in]      pitch: (0x206) 6020 motor control current, range [-30000,30000]
  * @param[in]      shoot: (0x207) 2006 motor control current, range [-10000,10000]
  * @param[in]      rev: (0x208) reserve motor control current
  * @retval         none
  */
/**
  * @brief          发送电机控制电流(0x205,0x206,0x207,0x208)
  * @param[in]      yaw: (0x205) 6020电机控制电流, 范围 [-30000,30000]
  * @param[in]      pitch: (0x206) 6020电机控制电流, 范围 [-30000,30000]
  * @param[in]      shoot: (0x207) 2006电机控制电流, 范围 [-10000,10000]
  * @param[in]      rev: (0x208) 保留，电机控制电流
  * @retval         none
  */
extern void CAN_cmd_chassis_steer(int16_t motor1, int16_t motor2, int16_t motor3, int16_t motor4);

/**
  * @brief          send control current of motor (0x201, 0x202, 0x203, 0x204)
  * @param[in]      motor1: (0x201) 3508 motor control current, range [-16384,16384] 
  * @param[in]      motor2: (0x202) 3508 motor control current, range [-16384,16384] 
  * @param[in]      motor3: (0x203) 3508 motor control current, range [-16384,16384] 
  * @param[in]      motor4: (0x204) 3508 motor control current, range [-16384,16384] 
  * @retval         none
  */
/**
  * @brief          发送电机控制电流(0x201,0x202,0x203,0x204)
  * @param[in]      motor1: (0x201) 3508电机控制电流, 范围 [-16384,16384]
  * @param[in]      motor2: (0x202) 3508电机控制电流, 范围 [-16384,16384]
  * @param[in]      motor3: (0x203) 3508电机控制电流, 范围 [-16384,16384]
  * @param[in]      motor4: (0x204) 3508电机控制电流, 范围 [-16384,16384]
  * @retval         none
  */
extern void CAN_cmd_gimbal(int16_t motor1, int16_t motor2);

/**
  * @brief          send CAN packet of ID 0x700, it will set chassis motor 3508 to quick ID setting
  * @param[in]      none
  * @retval         none
  */
/**
  * @brief          发送ID为0x700的CAN包,它会设置3508电机进入快速设置ID
  * @param[in]      none
  * @retval         none
  */
extern void CAN_cmd_chassis_reset_ID(void);

/**
  * @brief          send control current of motor (0x201, 0x202, 0x203, 0x204)
  * @param[in]      motor1: (0x201) 3508 motor control current, range [-16384,16384] 
  * @param[in]      motor2: (0x202) 3508 motor control current, range [-16384,16384] 
  * @param[in]      motor3: (0x203) 3508 motor control current, range [-16384,16384] 
  * @param[in]      motor4: (0x204) 3508 motor control current, range [-16384,16384] 
  * @retval         none
  */
/**
  * @brief          发送电机控制电流(0x201,0x202,0x203,0x204)
  * @param[in]      motor1: (0x201) 3508电机控制电流, 范围 [-16384,16384]
  * @param[in]      motor2: (0x202) 3508电机控制电流, 范围 [-16384,16384]
  * @param[in]      motor3: (0x203) 3508电机控制电流, 范围 [-16384,16384]
  * @param[in]      motor4: (0x204) 3508电机控制电流, 范围 [-16384,16384]
  * @retval         none
  */
extern void CAN_cmd_shoot_motor(int16_t motor1, int16_t motor2, int16_t motor3, int16_t motor4);

/**
  * @brief          send control current of motor (0x205, 0x206, 0x207, 0x208)
  * @param[in]      motor1: (0x205) 6020 motor control current, range [-30000,30000] 
  * @param[in]      motor2: (0x206) 6020 motor control current, range [-30000,30000]
  * @param[in]      motor3: (0x207) 6020 motor control current, range [-30000,30000]
  * @param[in]      motor4: (0x208) 6020 motor control current, range [-30000,30000]
  * @retval         none
  */
/**
  * @brief          发送电机控制电流(0x205,0x206,0x207,0x208)
  * @param[in]      motor1: (0x205) 6020电机控制电流, 范围 [-30000,30000]
  * @param[in]      motor2: (0x206) 6020电机控制电流, 范围 [-30000,30000]
  * @param[in]      motor3: (0x207) 6020电机控制电流, 范围 [-30000,30000]
  * @param[in]      motor4: (0x208) 6020电机控制电流, 范围 [-30000,30000]
  * @retval         none
  */
extern void CAN_cmd_shoot(int16_t motor1, int16_t motor2, int16_t motor3);
extern void CAN_cmd_trigger(int16_t trigger_cur);

/**
  * @brief          return the yaw 6020 motor data point
  * @param[in]      none
  * @retval         motor data point
  */
/**
  * @brief          返回底盘6020电机的数据指针
  * @param[in]      none
  * @retval         电机数据指针
  */
extern const motor_measure_t *get_chassis_steer_measure_point(uint8_t i);

/**
  * @brief          return the chassis 3508 motor data point
  * @param[in]      i: motor number,range [0,3]
  * @retval         motor data point
  */
/**
  * @brief          返回底盘电机 3508电机数据指针
  * @param[in]      i: 电机编号,范围[0,3]
  * @retval         电机数据指针
  */
extern const motor_measure_t *get_chassis_motor_measure_point(uint8_t i);


/**
  * @brief          return the yaw 6020 motor data point
  * @param[in]      none
  * @retval         motor data point
  */
/**
  * @brief          返回云台6020电机的数据指针
  * @param[in]      none
  * @retval         电机数据指针
  */
extern const motor_measure_t *get_gimbal_motor_measure_point(uint8_t i);

/**
  * @brief          return the trigger 2006 motor data point
  * @param[in]      none
  * @retval         motor data point
  */
/**
  * @brief          返回云台6020电机的数据指针
  * @param[in]      none
  * @retval         电机数据指针
  */
extern const motor_measure_t *get_shoot_motor_measure_point(uint8_t i);
extern const motor_measure_t *get_trigger_motor_measure_point(void);


extern void f_TransmitCMDtoG431(bool b_RClost, uint8_t us_ServoAngle1, uint8_t us_ServoAngle2, uint8_t us_ServoAngle3, uint16_t ui_SetFricRPM, uint16_t ui_SetZDTPosition);
extern const volatile gimbal_board_rx_t *get_gimbal_board_rx_point(void);
extern void get_gimbal_board_rx_snapshot(gimbal_board_rx_t *dst);
extern uint8_t board_rc_is_lost(void);
extern uint8_t board_imu_is_lost(void);
extern void CAN_send_chassis_rc_state(int16_t ch1, int16_t ch4, uint8_t flags, uint8_t seq);
extern void get_vision_cmd_snapshot(vision_cmd_t *dst);
extern uint8_t vision_is_lost(void);
extern uint8_t motor_is_online(const motor_measure_t *motor, uint32_t timeout_ms);

#endif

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

#include "CAN_receive.h"
#include "cmsis_os.h"
#include "main.h"
#include "dm4310_drv.h"
#include "dm_task.h"
#include <string.h>
//#include "detect_task.h"

extern CAN_HandleTypeDef hcan1;
extern CAN_HandleTypeDef hcan2;
//motor data read
#define get_motor_measure(ptr, data)                                                \
    {                                                                               \
        (ptr)->last_ecd = (ptr)->ecd;                                               \
        (ptr)->ecd = (uint16_t)((uint16_t)(data)[0] << 8 | (data)[1]);              \
        (ptr)->speed_rpm = (int16_t)((uint16_t)(data)[2] << 8 | (data)[3]);         \
        (ptr)->given_current = (int16_t)((uint16_t)(data)[4] << 8 | (data)[5]);     \
        (ptr)->temperate = (data)[6];                                               \
        (ptr)->last_rx_ms = HAL_GetTick();                                          \
    }
/*
motor data,  0:chassis motor1 3508; 1:chassis motor2 3508; 2:chassis motor3 3508; 3:chassis motor4 3508;
motor_gimbal[0]: yaw gimbal motor 6020 (0x205); motor_gimbal[1]: trigger motor 3508 (0x206) */
motor_measure_t motor_chassis[8];
motor_measure_t motor_gimbal[8];
static volatile gimbal_board_rx_t gimbal_board_rx = {0};
static volatile vision_cmd_t vision_cmd = {0};
static volatile uint8_t s_last_rc_seq = 0;
static volatile uint8_t s_rc_seq_inited = 0;
static volatile uint8_t s_rc_seq_stuck_cnt = 0;

/* 线程/中断安全且带短时邮箱满等待的统一 CAN 发送封装（局部缓冲防任务抢占篡改） */
static HAL_StatusTypeDef can_tx_safe(CAN_HandleTypeDef *hcan, CAN_TxHeaderTypeDef *tx_hdr, uint8_t tx_data[8])
{
    uint32_t send_mail_box;
    uint32_t wait_loops = 3000u; /* ~100us @ 168MHz，防突发连发 3 邮箱满静默丢帧 */
    while (HAL_CAN_GetTxMailboxesFreeLevel(hcan) == 0u && wait_loops > 0u)
    {
        wait_loops--;
    }

    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    HAL_StatusTypeDef ret = HAL_CAN_AddTxMessage(hcan, tx_hdr, tx_data, &send_mail_box);
    if (!primask)
    {
        __enable_irq();
    }
    return ret;
}

/**
  * @brief          hal库CAN回调函数,接收电机数据与双板通信帧
  * @param[in]      hcan:CAN句柄指针
  * @retval         none
  */
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    CAN_RxHeaderTypeDef rx_header;
    uint8_t rx_data[8];

    //can1 接收
    if(hcan->Instance == hcan1.Instance)
    {
        if(HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &rx_header, rx_data) == HAL_OK)
        {
            switch (rx_header.StdId)
            {
                case CAN_3508_M1_ID:
                    get_motor_measure(&motor_chassis[0], rx_data);
                    break;
                case CAN_3508_M2_ID:
                    get_motor_measure(&motor_chassis[1], rx_data);
                    break;
                case CAN_3508_M3_ID:
                    get_motor_measure(&motor_chassis[2], rx_data);
                    break;
                case CAN_3508_M4_ID:
                    get_motor_measure(&motor_chassis[3], rx_data);
                    break;
                case CAN_GIMBAL_M1_ID:
                    get_motor_measure(&motor_gimbal[0], rx_data);
                    break;
                case CAN_GIMBAL_M2_ID:
                    get_motor_measure(&motor_gimbal[1], rx_data);
                    break;
                default:
                    break;
            }
        }
    }
    //can2接收（双板通信干线：底盘 CAN2 <-> 云台 CAN1）
    else if(hcan->Instance == hcan2.Instance)
    {
        if(HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &rx_header, rx_data) == HAL_OK)
        {
            switch (rx_header.StdId)
            {
                case CAN_UP_TO_DOWN_IMU_ID:
                {
                    fp32 yaw_val = 0.0f, gz_val = 0.0f;
                    memcpy(&yaw_val, &rx_data[0], 4);
                    memcpy(&gz_val,  &rx_data[4], 4);
                    gimbal_board_rx.gimbal_yaw     = yaw_val;
                    gimbal_board_rx.gimbal_gyro_z  = gz_val;
                    gimbal_board_rx.last_imu_rx_ms = HAL_GetTick();
                    break;
                }
                case CAN_UP_TO_DOWN_RC_ID:
                {
                    uint8_t flags = rx_data[6];
                    uint8_t rx_seq = rx_data[7];
                    gimbal_board_rx.ch0        = (int16_t)((uint16_t)rx_data[0] << 8 | rx_data[1]);
                    gimbal_board_rx.ch2        = (int16_t)((uint16_t)rx_data[2] << 8 | rx_data[3]);
                    gimbal_board_rx.ch3        = (int16_t)((uint16_t)rx_data[4] << 8 | rx_data[5]);
                    gimbal_board_rx.safe_stop  = (flags & UP_FLAG_SAFE_STOP_BIT) ? 1u : 0u;
                    gimbal_board_rx.s0         = (uint8_t)((flags >> UP_FLAG_S0_SHIFT) & 0x03u);
                    gimbal_board_rx.s1         = (uint8_t)((flags >> UP_FLAG_S1_SHIFT) & 0x03u);
                    gimbal_board_rx.imu_ready  = (flags & UP_FLAG_IMU_READY_BIT) ? 1u : 0u;
                    gimbal_board_rx.fric_ready = (flags & UP_FLAG_FRIC_READY_BIT) ? 1u : 0u;
                    gimbal_board_rx.dm_folded  = (flags & UP_FLAG_DM_FOLDED_BIT) ? 1u : 0u;
                    gimbal_board_rx.seq        = rx_seq;

                    /* 滚动心跳校验：防止发送端死循环重发同一序号陈旧帧 */
                    if (!s_rc_seq_inited || rx_seq != s_last_rc_seq)
                    {
                        s_rc_seq_inited = 1u;
                        s_last_rc_seq = rx_seq;
                        s_rc_seq_stuck_cnt = 0u;
                        gimbal_board_rx.last_rc_rx_ms = HAL_GetTick();
                    }
                    else if (s_rc_seq_stuck_cnt < 20u)
                    {
                        s_rc_seq_stuck_cnt++;
                        gimbal_board_rx.last_rc_rx_ms = HAL_GetTick();
                    }
                    break;
                }
                case CAN_VISION_CMD_ID:
                    vision_cmd.control          = rx_data[0];
                    vision_cmd.shoot            = rx_data[1];
                    vision_cmd.yaw              = (fp32)(int16_t)((uint16_t)rx_data[2] << 8 | rx_data[3]) * 1e-4f;
                    vision_cmd.pitch            = (fp32)(int16_t)((uint16_t)rx_data[4] << 8 | rx_data[5]) * 1e-4f;
                    vision_cmd.horizon_distance = (fp32)(int16_t)((uint16_t)rx_data[6] << 8 | rx_data[7]) * 1e-4f;
                    vision_cmd.last_rx_ms       = HAL_GetTick();
                    break;
                case CAN_VISION_FEED_ID:
                    gimbal_board_rx.reported_bullet_speed = (fp32)(int16_t)((uint16_t)rx_data[0] << 8 | rx_data[1]) * 1e-2f;
                    break;
                default:
                    break;
            }
        }
    }
}

void CAN_cmd_chassis_steer(int16_t motor1, int16_t motor2, int16_t motor3, int16_t motor4)
{
    CAN_TxHeaderTypeDef tx_msg;
    uint8_t tx_data[8];
    tx_msg.StdId = CAN_STEER_ALL_ID;
    tx_msg.IDE = CAN_ID_STD;
    tx_msg.RTR = CAN_RTR_DATA;
    tx_msg.DLC = 0x08;
    tx_msg.TransmitGlobalTime = DISABLE;
    tx_data[0] = (uint8_t)(motor1 >> 8);
    tx_data[1] = (uint8_t)motor1;
    tx_data[2] = (uint8_t)(motor2 >> 8);
    tx_data[3] = (uint8_t)motor2;
    tx_data[4] = (uint8_t)(motor3 >> 8);
    tx_data[5] = (uint8_t)motor3;
    tx_data[6] = (uint8_t)(motor4 >> 8);
    tx_data[7] = (uint8_t)motor4;
    (void)can_tx_safe(&STEER_CAN, &tx_msg, tx_data);
}

void CAN_cmd_gimbal(int16_t motor1, int16_t motor2)
{
    CAN_TxHeaderTypeDef tx_msg;
    uint8_t tx_data[8];
    tx_msg.StdId = CAN_GIMBAL_ALL_ID;
    tx_msg.IDE = CAN_ID_STD;
    tx_msg.RTR = CAN_RTR_DATA;
    tx_msg.DLC = 0x08;
    tx_msg.TransmitGlobalTime = DISABLE;
    tx_data[0] = (uint8_t)(motor1 >> 8);
    tx_data[1] = (uint8_t)motor1;
    tx_data[2] = (uint8_t)(motor2 >> 8);
    tx_data[3] = (uint8_t)motor2;
    tx_data[4] = 0;
    tx_data[5] = 0;
    tx_data[6] = 0;
    tx_data[7] = 0;
    (void)can_tx_safe(&GIMBAL_CAN, &tx_msg, tx_data);
}

void CAN_cmd_shoot(int16_t motor1, int16_t motor2, int16_t motor3)
{
    CAN_TxHeaderTypeDef tx_msg;
    uint8_t tx_data[8];
    tx_msg.StdId = CAN_SHOOT_ALL_ID;
    tx_msg.IDE = CAN_ID_STD;
    tx_msg.RTR = CAN_RTR_DATA;
    tx_msg.DLC = 0x08;
    tx_msg.TransmitGlobalTime = DISABLE;
    tx_data[0] = (uint8_t)(motor1 >> 8);
    tx_data[1] = (uint8_t)motor1;
    tx_data[2] = (uint8_t)(motor2 >> 8);
    tx_data[3] = (uint8_t)motor2;
    tx_data[4] = (uint8_t)(motor3 >> 8);
    tx_data[5] = (uint8_t)motor3;
    tx_data[6] = 0;
    tx_data[7] = 0;
    (void)can_tx_safe(&SHOOT_CAN, &tx_msg, tx_data);
}

void CAN_cmd_trigger(int16_t trigger_cur)
{
    CAN_TxHeaderTypeDef tx_msg;
    uint8_t tx_data[8];
    tx_msg.StdId = CAN_TRIGGER_ALL_ID;
    tx_msg.IDE = CAN_ID_STD;
    tx_msg.RTR = CAN_RTR_DATA;
    tx_msg.DLC = 0x08;
    tx_msg.TransmitGlobalTime = DISABLE;
    tx_data[0] = 0;
    tx_data[1] = 0;
    tx_data[2] = (uint8_t)(trigger_cur >> 8);
    tx_data[3] = (uint8_t)trigger_cur;
    tx_data[4] = 0;
    tx_data[5] = 0;
    tx_data[6] = 0;
    tx_data[7] = 0;
    (void)can_tx_safe(&TRIGGER_CAN, &tx_msg, tx_data);
}

void CAN_cmd_chassis_reset_ID(void)
{
    CAN_TxHeaderTypeDef tx_msg;
    uint8_t tx_data[8] = {0};
    tx_msg.StdId = 0x700;
    tx_msg.IDE = CAN_ID_STD;
    tx_msg.RTR = CAN_RTR_DATA;
    tx_msg.DLC = 0x08;
    tx_msg.TransmitGlobalTime = DISABLE;
    (void)can_tx_safe(&CHASSIS_CAN, &tx_msg, tx_data);
}

void CAN_cmd_shoot_motor(int16_t motor1, int16_t motor2, int16_t motor3, int16_t motor4)
{
    CAN_TxHeaderTypeDef tx_msg;
    uint8_t tx_data[8];
    tx_msg.StdId = CAN_CHASSIS_ALL_ID;
    tx_msg.IDE = CAN_ID_STD;
    tx_msg.RTR = CAN_RTR_DATA;
    tx_msg.DLC = 0x08;
    tx_msg.TransmitGlobalTime = DISABLE;
    tx_data[0] = (uint8_t)(motor1 >> 8);
    tx_data[1] = (uint8_t)motor1;
    tx_data[2] = (uint8_t)(motor2 >> 8);
    tx_data[3] = (uint8_t)motor2;
    tx_data[4] = (uint8_t)(motor3 >> 8);
    tx_data[5] = (uint8_t)motor3;
    tx_data[6] = (uint8_t)(motor4 >> 8);
    tx_data[7] = (uint8_t)motor4;
    (void)can_tx_safe(&CHASSIS_CAN, &tx_msg, tx_data);
}

const motor_measure_t *get_chassis_steer_measure_point(uint8_t i)
{
    return &motor_chassis[i & 0x07u];
}

const motor_measure_t *get_chassis_motor_measure_point(uint8_t i)
{
    return &motor_chassis[i & 0x03u];
}

const motor_measure_t *get_gimbal_motor_measure_point(uint8_t i)
{
    return &motor_gimbal[i & 0x07u];
}

const motor_measure_t *get_shoot_motor_measure_point(uint8_t i)
{
    return &motor_gimbal[(i + 2u) & 0x07u];
}

const motor_measure_t *get_trigger_motor_measure_point(void)
{
    return &motor_gimbal[1];
}

void f_TransmitCMDtoG431(bool b_RClost, uint8_t us_ServoAngle1, uint8_t us_ServoAngle2, uint8_t us_ServoAngle3, uint16_t ui_SetFricRPM, uint16_t ui_SetZDTPosition)
{
    CAN_TxHeaderTypeDef tx_msg;
    uint8_t tx_data[8];
    tx_msg.StdId = CAN_G431_TX_ID;
    tx_msg.IDE = CAN_ID_STD;
    tx_msg.RTR = CAN_RTR_DATA;
    tx_msg.DLC = 0x08;
    tx_msg.TransmitGlobalTime = DISABLE;
    tx_data[0] = (uint8_t)b_RClost;
    tx_data[1] = us_ServoAngle1;
    tx_data[2] = us_ServoAngle2;
    tx_data[3] = us_ServoAngle3;
    tx_data[4] = (uint8_t)(ui_SetFricRPM >> 8);
    tx_data[5] = (uint8_t)ui_SetFricRPM;
    tx_data[6] = (uint8_t)(ui_SetZDTPosition >> 8);
    tx_data[7] = (uint8_t)ui_SetZDTPosition;
    (void)can_tx_safe(&CHASSIS_CAN, &tx_msg, tx_data);
}

const volatile gimbal_board_rx_t *get_gimbal_board_rx_point(void)
{
    return &gimbal_board_rx;
}

/* 原子快照拷贝：彻底消除 -O3 寄存器缓存与 CAN2 中断抢占造成的跨字段撕裂读取 */
void get_gimbal_board_rx_snapshot(gimbal_board_rx_t *dst)
{
    if (dst == NULL)
    {
        return;
    }
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    *dst = gimbal_board_rx;
    if (!primask)
    {
        __enable_irq();
    }
}

uint8_t board_rc_is_lost(void)
{
    uint32_t last_ms = gimbal_board_rx.last_rc_rx_ms;
    if (last_ms == 0u)
    {
        return 1u;
    }
    return ((HAL_GetTick() - last_ms) > BOARD_RC_TIMEOUT_MS) ? 1u : 0u;
}

uint8_t board_imu_is_lost(void)
{
    uint32_t last_ms = gimbal_board_rx.last_imu_rx_ms;
    if (last_ms == 0u)
    {
        return 1u;
    }
    return ((HAL_GetTick() - last_ms) > BOARD_IMU_TIMEOUT_MS) ? 1u : 0u;
}

/**
  * @brief          底盘 CAN2 -> 云台 CAN1 转发底盘本地 DR16 遥控通道与状态 (0x303, 200Hz)
  *                 [0..1]=ch1(Pitch), [2..3]=ch4(拨轮), [4]=flags(safe_stop/s0/s1), [5..6]=0, [7]=seq
  */
void CAN_send_chassis_rc_state(int16_t ch1, int16_t ch4, uint8_t flags, uint8_t seq)
{
    CAN_TxHeaderTypeDef tx_msg;
    uint8_t tx_data[8];
    tx_msg.StdId = CAN_DOWN_TO_UP_RC_ID;
    tx_msg.IDE = CAN_ID_STD;
    tx_msg.RTR = CAN_RTR_DATA;
    tx_msg.DLC = 0x08;
    tx_msg.TransmitGlobalTime = DISABLE;
    tx_data[0] = (uint8_t)(ch1 >> 8);
    tx_data[1] = (uint8_t)(ch1 & 0xFF);
    tx_data[2] = (uint8_t)(ch4 >> 8);
    tx_data[3] = (uint8_t)(ch4 & 0xFF);
    tx_data[4] = flags;
    tx_data[5] = 0u;
    tx_data[6] = 0u;
    tx_data[7] = seq;
    (void)can_tx_safe(&BOARD_COMM_CAN, &tx_msg, tx_data);
}

void get_vision_cmd_snapshot(vision_cmd_t *dst)
{
    if (dst == NULL)
    {
        return;
    }
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    *dst = vision_cmd;
    if (!primask)
    {
        __enable_irq();
    }
}

uint8_t vision_is_lost(void)
{
    uint32_t last_ms = vision_cmd.last_rx_ms;
    if (last_ms == 0u)
    {
        return 1u;
    }
    return ((HAL_GetTick() - last_ms) > VISION_OFFLINE_TIMEOUT_MS) ? 1u : 0u;
}

uint8_t motor_is_online(const motor_measure_t *motor, uint32_t timeout_ms)
{
    if (motor == NULL || motor->last_rx_ms == 0u)
    {
        return 0u;
    }
    return ((HAL_GetTick() - motor->last_rx_ms) <= timeout_ms) ? 1u : 0u;
}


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
#include "FreeRTOS.h"
#include "task.h"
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

motor_measure_t motor_chassis[8];
motor_measure_t motor_gimbal[8];

/* 线程/中断安全且带短时邮箱满等待的统一 CAN 发送封装（局部缓冲防高优先级任务抢占篡改） */
static HAL_StatusTypeDef can_tx_safe(CAN_HandleTypeDef *hcan, CAN_TxHeaderTypeDef *tx_hdr, uint8_t tx_data[8])
{
    uint32_t send_mail_box;
    uint32_t wait_loops = 3000u; /* ~100us @ 168MHz，防摩擦轮与达妙连发时邮箱满丢帧 */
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
  * @brief          hal库CAN回调函数,接收电机数据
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
    //can2接收（摩擦轮 + 达妙双关节）
    else if(hcan->Instance == hcan2.Instance)
    {
        if(HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &rx_header, rx_data) == HAL_OK)
        {
            switch (rx_header.StdId)
            {
                case CAN_STEER_M1_ID:
                    get_motor_measure(&motor_chassis[4], rx_data);
                    break;
                case CAN_STEER_M2_ID:
                    get_motor_measure(&motor_chassis[5], rx_data);
                    break;
                case CAN_STEER_M3_ID:
                    get_motor_measure(&motor_chassis[6], rx_data);
                    break;
                case CAN_STEER_M4_ID:
                    get_motor_measure(&motor_chassis[7], rx_data);
                    break;
                case CAN_TRIGGER_ID:
                    get_motor_measure(&motor_gimbal[2], rx_data);
                    break;
                case CAN_FRIC_LEFT:
                    get_motor_measure(&motor_gimbal[3], rx_data);
                    break;
                case CAN_FRIC_RIGHT:
                    get_motor_measure(&motor_gimbal[4], rx_data);
                    break;
                case 0x12:  // 4340 的 MST_ID
                    dm4310_fbdata(&dm_motor_4340, rx_data);
                    break;
                case 0x11:  // 4310 的 MST_ID
                    dm4310_fbdata(&dm_motor_4310, rx_data);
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

/**
  * @brief          云台 CAN1 -> 底盘 CAN2 发送云台惯导绝对 Yaw 角与世界系 Z 轴角速度 (0x301, 1kHz)
  */
void CAN_send_gimbal_imu(fp32 yaw_rad, fp32 gyro_z_rads)
{
    CAN_TxHeaderTypeDef tx_msg;
    uint8_t tx_data[8];
    tx_msg.StdId = CAN_UP_TO_DOWN_IMU_ID;
    tx_msg.IDE = CAN_ID_STD;
    tx_msg.RTR = CAN_RTR_DATA;
    tx_msg.DLC = 0x08;
    tx_msg.TransmitGlobalTime = DISABLE;
    memcpy(&tx_data[0], &yaw_rad, 4);
    memcpy(&tx_data[4], &gyro_z_rads, 4);
    (void)can_tx_safe(&BOARD_COMM_CAN, &tx_msg, tx_data);
}

/**
  * @brief          云台 CAN1 -> 底盘 CAN2 发送遥控通道、状态标志与心跳 (0x302, 200Hz)
  */
void CAN_send_gimbal_rc_state(int16_t ch0, int16_t ch2, int16_t ch3, uint8_t flags, uint8_t seq)
{
    CAN_TxHeaderTypeDef tx_msg;
    uint8_t tx_data[8];
    tx_msg.StdId = CAN_UP_TO_DOWN_RC_ID;
    tx_msg.IDE = CAN_ID_STD;
    tx_msg.RTR = CAN_RTR_DATA;
    tx_msg.DLC = 0x08;
    tx_msg.TransmitGlobalTime = DISABLE;
    tx_data[0] = (uint8_t)(ch0 >> 8);
    tx_data[1] = (uint8_t)(ch0 & 0xFF);
    tx_data[2] = (uint8_t)(ch2 >> 8);
    tx_data[3] = (uint8_t)(ch2 & 0xFF);
    tx_data[4] = (uint8_t)(ch3 >> 8);
    tx_data[5] = (uint8_t)(ch3 & 0xFF);
    tx_data[6] = flags;
    tx_data[7] = seq;
    (void)can_tx_safe(&BOARD_COMM_CAN, &tx_msg, tx_data);
}

uint8_t motor_is_online(const motor_measure_t *motor, uint32_t timeout_ms)
{
    if (motor == NULL || motor->last_rx_ms == 0u)
    {
        return 0u;
    }
    return ((HAL_GetTick() - motor->last_rx_ms) <= timeout_ms) ? 1u : 0u;
}


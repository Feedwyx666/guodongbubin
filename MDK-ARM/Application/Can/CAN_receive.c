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
#define get_motor_measure(ptr, data)                                    \
    {                                                                   \
        (ptr)->last_ecd = (ptr)->ecd;                                   \
        (ptr)->ecd = (uint16_t)((data)[0] << 8 | (data)[1]);            \
        (ptr)->speed_rpm = (uint16_t)((data)[2] << 8 | (data)[3]);      \
        (ptr)->given_current = (uint16_t)((data)[4] << 8 | (data)[5]);  \
        (ptr)->temperate = (data)[6];                                   \
    }
/*
motor data,  0:chassis motor1 3508;1:chassis motor3 3508;2:chassis motor3 3508;3:chassis motor4 3508;
4:yaw gimbal motor 6020;5:pitch gimbal motor 6020;6:trigger motor 2006;
电机数据, 0:底盘电机1 3508电机,  1:底盘电机2 3508电机,2:底盘电机3 3508电机,3:底盘电机4 3508电机;
4:yaw云台电机 6020电机; 5:pitch云台电机 6020电机; 6:拨弹电机 2006电机*/
motor_measure_t motor_chassis[8];
motor_measure_t motor_gimbal[8];
static gimbal_board_rx_t gimbal_board_rx = {0};

static CAN_TxHeaderTypeDef  steer_tx_message;
static uint8_t              steer_can_send_data[8];
static CAN_TxHeaderTypeDef  gimbal_tx_message;
static uint8_t              gimbal_can_send_data[8];
static CAN_TxHeaderTypeDef  chassis_tx_message;
static uint8_t              chassis_can_send_data[8];
static CAN_TxHeaderTypeDef  shoot_tx_message;
static uint8_t              shoot_can_send_data[8];
static CAN_TxHeaderTypeDef  trigger_tx_message;
static uint8_t              trigger_can_send_data[8];

	
//uint32_t t;
	
/**
  * @brief          hal CAN fifo call back, receive motor data
  * @param[in]      hcan, the point to CAN handle
  * @retval         none
  */
/**
  * @brief          hal库CAN回调函数,接收电机数据
  * @param[in]      hcan:CAN句柄指针
  * @retval         none
  */
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    CAN_RxHeaderTypeDef rx_header;
    uint8_t rx_data[8];
	
//	t++;
//	if(t>=20000)
//		t = 0;
   //can1 接收
	if(hcan->Instance == hcan1.Instance)
	{
		if(HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &rx_header,rx_data) == HAL_OK)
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

		if(HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &rx_header,rx_data) == HAL_OK)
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
					gimbal_board_rx.ch0        = (int16_t)((uint16_t)rx_data[0] << 8 | rx_data[1]);
					gimbal_board_rx.ch2        = (int16_t)((uint16_t)rx_data[2] << 8 | rx_data[3]);
					gimbal_board_rx.ch3        = (int16_t)((uint16_t)rx_data[4] << 8 | rx_data[5]);
					gimbal_board_rx.safe_stop  = (flags & UP_FLAG_SAFE_STOP_BIT) ? 1u : 0u;
					gimbal_board_rx.s0         = (uint8_t)((flags >> UP_FLAG_S0_SHIFT) & 0x03u);
					gimbal_board_rx.s1         = (uint8_t)((flags >> UP_FLAG_S1_SHIFT) & 0x03u);
					gimbal_board_rx.imu_ready  = (flags & UP_FLAG_IMU_READY_BIT) ? 1u : 0u;
					gimbal_board_rx.fric_ready = (flags & UP_FLAG_FRIC_READY_BIT) ? 1u : 0u;
					gimbal_board_rx.seq        = rx_data[7];
					gimbal_board_rx.last_rc_rx_ms = HAL_GetTick();
					break;
				}
				default:
					break;
			}
		}

	}
}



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
void CAN_cmd_chassis_steer(int16_t motor1, int16_t motor2, int16_t motor3, int16_t motor4)
{
    uint32_t send_mail_box;
    steer_tx_message.StdId = CAN_STEER_ALL_ID;
    steer_tx_message.IDE = CAN_ID_STD;
    steer_tx_message.RTR = CAN_RTR_DATA;
    steer_tx_message.DLC = 0x08;
    steer_can_send_data[0] = (motor1 >> 8);
    steer_can_send_data[1] = motor1;
    steer_can_send_data[2] = (motor2 >> 8);
    steer_can_send_data[3] = motor2;
    steer_can_send_data[4] = (motor3 >> 8);
    steer_can_send_data[5] = motor3;
    steer_can_send_data[6] = (motor4 >> 8);
    steer_can_send_data[7] = motor4;
    HAL_CAN_AddTxMessage(&STEER_CAN, &steer_tx_message, steer_can_send_data, &send_mail_box);
}

/**
  * @brief          发送电机控制电流(0x205,0x206,0x207,0x208)
  * @param[in]      motor1: (0x205) 2006电机控制电流, 范围 [-30000,30000]
  * @param[in]      motor2: (0x206) 6020电机控制电流, 范围 [-30000,30000]
  * @retval         none
  */
void CAN_cmd_gimbal(int16_t motor1, int16_t motor2)
{
    uint32_t send_mail_box;
    gimbal_tx_message.StdId = CAN_GIMBAL_ALL_ID;
    gimbal_tx_message.IDE = CAN_ID_STD;
    gimbal_tx_message.RTR = CAN_RTR_DATA;
    gimbal_tx_message.DLC = 0x08;
    gimbal_can_send_data[0] = (motor1 >> 8);
    gimbal_can_send_data[1] = motor1;
    gimbal_can_send_data[2] = (motor2 >> 8);
    gimbal_can_send_data[3] = motor2;
    gimbal_can_send_data[4] = 0;
    gimbal_can_send_data[5] = 0;
    gimbal_can_send_data[6] = 0;
    gimbal_can_send_data[7] = 0;
    HAL_CAN_AddTxMessage(&GIMBAL_CAN, &gimbal_tx_message, gimbal_can_send_data, &send_mail_box);
}

/**
  * @brief          发送电机控制电流(0x204,0x202,0x203)
  * @param[in]      motor1: (0x205) triggerfric电机控制电流, 范围 [-30000,30000]
  * @param[in]      motor2: (0x206) fric电机控制电流, 范围 [-30000,30000]
  * @param[in]      motor3: (0x207) fric电机控制电流, 范围 [-30000,30000]
  * @retval         none
  */
void CAN_cmd_shoot(int16_t motor1, int16_t motor2, int16_t motor3)
{
    uint32_t send_mail_box;
    shoot_tx_message.StdId = CAN_SHOOT_ALL_ID;
    shoot_tx_message.IDE = CAN_ID_STD;
    shoot_tx_message.RTR = CAN_RTR_DATA;
    shoot_tx_message.DLC = 0x08;
    shoot_can_send_data[0] = (motor1 >> 8);
    shoot_can_send_data[1] = motor1;
    shoot_can_send_data[2] = (motor2 >> 8);
    shoot_can_send_data[3] = motor2;
    shoot_can_send_data[4] = (motor3 >> 8);
    shoot_can_send_data[5] = motor3;
    shoot_can_send_data[6] = 0;
    shoot_can_send_data[7] = 0;
    taskENTER_CRITICAL();
    HAL_CAN_AddTxMessage(&SHOOT_CAN, &shoot_tx_message, shoot_can_send_data, &send_mail_box);
    taskEXIT_CRITICAL();
}

/**
  * @brief          发送拨弹电机控制电流 (CAN1 0x1FF, ID 6 -> 字节 [2..3])
  * @param[in]      trigger_cur: 拨弹电机控制电流 (2006: [-10000,10000], 3508: [-16384,16384])
  * @retval         none
  */
void CAN_cmd_trigger(int16_t trigger_cur)
{
    uint32_t send_mail_box;
    trigger_tx_message.StdId = CAN_TRIGGER_ALL_ID;
    trigger_tx_message.IDE = CAN_ID_STD;
    trigger_tx_message.RTR = CAN_RTR_DATA;
    trigger_tx_message.DLC = 0x08;
    trigger_can_send_data[0] = 0;
    trigger_can_send_data[1] = 0;
    trigger_can_send_data[2] = (trigger_cur >> 8);
    trigger_can_send_data[3] = trigger_cur;
    trigger_can_send_data[4] = 0;
    trigger_can_send_data[5] = 0;
    trigger_can_send_data[6] = 0;
    trigger_can_send_data[7] = 0;

    taskENTER_CRITICAL();
    HAL_CAN_AddTxMessage(&TRIGGER_CAN, &trigger_tx_message, trigger_can_send_data, &send_mail_box);
    taskEXIT_CRITICAL();
}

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
void CAN_cmd_chassis_reset_ID(void)
{
    uint32_t send_mail_box;
    chassis_tx_message.StdId = 0x700;
    chassis_tx_message.IDE = CAN_ID_STD;
    chassis_tx_message.RTR = CAN_RTR_DATA;
    chassis_tx_message.DLC = 0x08;
    chassis_can_send_data[0] = 0;
    chassis_can_send_data[1] = 0;
    chassis_can_send_data[2] = 0;
    chassis_can_send_data[3] = 0;
    chassis_can_send_data[4] = 0;
    chassis_can_send_data[5] = 0;
    chassis_can_send_data[6] = 0;
    chassis_can_send_data[7] = 0;

    HAL_CAN_AddTxMessage(&CHASSIS_CAN, &chassis_tx_message, chassis_can_send_data, &send_mail_box);
}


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
void CAN_cmd_shoot_motor(int16_t motor1, int16_t motor2, int16_t motor3, int16_t motor4)
{
    uint32_t send_mail_box;
    chassis_tx_message.StdId = CAN_CHASSIS_ALL_ID;
    chassis_tx_message.IDE = CAN_ID_STD;
    chassis_tx_message.RTR = CAN_RTR_DATA;
    chassis_tx_message.DLC = 0x08;
    chassis_can_send_data[0] = motor1 >> 8;
    chassis_can_send_data[1] = motor1;
    chassis_can_send_data[2] = motor2 >> 8;
    chassis_can_send_data[3] = motor2;
    chassis_can_send_data[4] = motor3 >> 8;
    chassis_can_send_data[5] = motor3;
    chassis_can_send_data[6] = motor4 >> 8;
    chassis_can_send_data[7] = motor4;
	
    HAL_CAN_AddTxMessage(&CHASSIS_CAN, &chassis_tx_message, chassis_can_send_data, &send_mail_box);
}

/**
  * @brief          return the trigger 2006 motor data point
  * @param[in]      none
  * @retval         motor data point
  */
/**
  * @brief          返回底盘6020电机的数据指针
  * @param[in]      none
  * @retval         电机数据指针
  */
const motor_measure_t *get_chassis_steer_measure_point(uint8_t i)
{
    return &motor_chassis[i];
}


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
const motor_measure_t *get_chassis_motor_measure_point(uint8_t i)
{
    return &motor_chassis[i];
}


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
const motor_measure_t *get_gimbal_motor_measure_point(uint8_t i)
{
    return &motor_gimbal[i];
}

/**
  * @brief          i=0时，trigger；i=1时，fric_left；i=2时，fric_right
  * @param[in]      none
  * @retval         电机数据指针
  */
const motor_measure_t *get_shoot_motor_measure_point(uint8_t i)
{
    return &motor_gimbal[i+2];
}

/**
  * @brief          返回拨弹电机数据指针 (CAN1 ID 6, 反馈 StdId 0x206)
  * @retval         电机数据指针
  */
const motor_measure_t *get_trigger_motor_measure_point(void)
{
    return &motor_gimbal[1];
}


void f_TransmitCMDtoG431(bool b_RClost, uint8_t us_ServoAngle1, uint8_t us_ServoAngle2, uint8_t us_ServoAngle3, uint16_t ui_SetFricRPM, uint16_t ui_SetZDTPosition)
{
	uint32_t send_mail_box;
    chassis_tx_message.StdId = CAN_G431_TX_ID;
    chassis_tx_message.IDE = CAN_ID_STD;
    chassis_tx_message.RTR = CAN_RTR_DATA;
    chassis_tx_message.DLC = 0x08;
    chassis_can_send_data[0] = b_RClost;
    chassis_can_send_data[1] = us_ServoAngle1;
    chassis_can_send_data[2] = us_ServoAngle2;
    chassis_can_send_data[3] = us_ServoAngle3;
    chassis_can_send_data[4] = ui_SetFricRPM >> 8;
    chassis_can_send_data[5] = ui_SetFricRPM;
    chassis_can_send_data[6] = ui_SetZDTPosition >> 8;
    chassis_can_send_data[7] = ui_SetZDTPosition;
	
    HAL_CAN_AddTxMessage(&CHASSIS_CAN, &chassis_tx_message, chassis_can_send_data, &send_mail_box);
	
	
}

const gimbal_board_rx_t *get_gimbal_board_rx_point(void)
{
    return &gimbal_board_rx;
}

uint8_t board_rc_is_lost(void)
{
    if (gimbal_board_rx.last_rc_rx_ms == 0)
        return 1;
    return (HAL_GetTick() - gimbal_board_rx.last_rc_rx_ms) > BOARD_RC_TIMEOUT_MS;
}

uint8_t board_imu_is_lost(void)
{
    if (gimbal_board_rx.last_imu_rx_ms == 0)
        return 1;
    return (HAL_GetTick() - gimbal_board_rx.last_imu_rx_ms) > BOARD_IMU_TIMEOUT_MS;
}


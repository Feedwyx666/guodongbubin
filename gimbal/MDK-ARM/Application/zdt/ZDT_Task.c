#include "FreeRTOS.h"
#include "task.h"
#include "cmsis_os.h"
#include "main.h"
#include "ZDT_Task.h"


#include "dma.h"
#include "usart.h"
#include "CAN_receive.h"
#include "pid.h"


#include "Emm_V5.h"
#include <stdbool.h>
#include "remote_control.h"

#include "Servo.h"

#define GIMBAL_YAW_CHANNEL 0

static const RC_ctrl_t *rc;
extern __IO uint8_t Status;

__IO uint8_t KeyStatus;

static void f_ZDT_SetVel(uint8_t addr, int16_t vel);
//0-5600
void ZDT_Task(void const * argument)
{

	osDelay(100);
//	Emm_V5_Vel_Control(1, 0, 1000, 0, 0);
	for(;;)
	{
		rc = get_remote_control_point();
//		f_ZDT_SetVel(1,500);
		
//		osDelay(500);
		
		
		f_ZDT_SetVel(ZDT_MOTOR_YAW, rc->rc.ch[GIMBAL_YAW_CHANNEL]);
		osDelay(10);
		
		f_ZDT_SetVel(ZDT_MOTOR_PITCH,  -rc->rc.ch[GIMBAL_PITCH_CHANNEL]);
		osDelay(10);
		
//		f_ZDT_SetVel(ZDT_MOTOR_SHOOT, - rc->rc.ch[GIMBAL_SHOOT_CHANNEL]);
		osDelay(10);
		
		if(rc->rc.ch[3] > 330 && rc->rc.s[GLOBAL_STOP_CHANNEL]!=RC_SW_DOWN && !rc_is_lost())
		{
			Emm_V5_Pos_Control(ZDT_MOTOR_SHOOT, 0, 5000, 0, 49778, 1, 0);
			
			osDelay(600);
			
			Emm_V5_Pos_Control(ZDT_MOTOR_SHOOT, 1, 5000, 0, 0, 1, 0);
			;
			
		}
		if(rc->rc.ch[3] <  -330 && rc->rc.s[GLOBAL_STOP_CHANNEL]!=RC_SW_DOWN && !rc_is_lost())
		{
			
			while(rc->rc.ch[3] >  -330)
				osDelay(50);
			Status++;
			if(Status == 4)
				Status = 0;
			osDelay(100);
		}
		
		  
//		else if(rc->rc.ch[3] < -330 && rc->rc.s[GLOBAL_STOP_CHANNEL]!=RC_SW_DOWN && !rc_is_lost())
//			Emm_V5_Pos_Control(ZDT_MOTOR_SHOOT, 1, 3000, 200, 0, 1, 0);
		
			
		osDelay(10);
		
	}
	
	
}


void ZDT_motor_Init(void)
{
	__HAL_UART_CLEAR_IDLEFLAG(&huart1); 											// 清除IDLE标志
	__HAL_UART_ENABLE_IT(&huart1, UART_IT_IDLE); 							// 使能串UART1 IDLE中断
	HAL_UART_Receive_DMA(&huart1, (uint8_t *)rxCmd, CMD_LEN); // 开启DMA接收模式
	HAL_Delay(20);
	Emm_V5_En_Control(ZDT_MOTOR_PITCH, true, 0);
	HAL_Delay(20);
	Emm_V5_En_Control(ZDT_MOTOR_YAW, true, 0);
	HAL_Delay(20);
	Emm_V5_En_Control(ZDT_MOTOR_SHOOT, true, 0);
	HAL_Delay(20);
	Emm_V5_En_Control(1, true, 0);
	HAL_Delay(20);
	Emm_V5_Reset_CurPos_To_Zero(ZDT_MOTOR_SHOOT);
	HAL_Delay(20);
	Emm_V5_Reset_CurPos_To_Zero(1);
}

static void f_ZDT_SetVel(uint8_t addr, int16_t vel)
{
	if(vel > RC_MIN_LIMIT && rc->rc.s[GLOBAL_STOP_CHANNEL]!=RC_SW_DOWN && !rc_is_lost())
			Emm_V5_Vel_Control(addr, 0, vel, 0, 0);
		else if (vel < -RC_MIN_LIMIT && rc->rc.s[GLOBAL_STOP_CHANNEL]!=RC_SW_DOWN && !rc_is_lost())
			Emm_V5_Vel_Control(addr, 1, -vel, 0, 0);
		else
			Emm_V5_Vel_Control(addr, 0, 0, 0, 0);
	
}


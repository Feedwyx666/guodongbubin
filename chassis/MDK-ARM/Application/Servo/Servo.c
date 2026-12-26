#include "Servo.h"
#include "FreeRTOS.h"
#include "task.h"
#include "cmsis_os.h"
#include "tim.h"


//angle3   90 -> 0
//angle2   45 -> 135
//angle1   90 -> 0

// [1] = 45
// [2] = 130
// [0] = 90
void f_Servo_Init(void);
void f_Servo_Set_Angle(uint8_t us_pwm, uint16_t ui_Angle);
__IO uint8_t Status;
__IO  uint16_t ui_ServoAngle[6] = {0,0,0,0,0,0};
//__IO uint8_t Status = 0;
//volatile uint16_t Angle1=180,Angle2=180,Angle3=180;


void Servo_Task(void const * argument)
{
//				ui_ServoAngle[0] = 90;
//				ui_ServoAngle[1] = 45;
//				ui_ServoAngle[2] = 130;
//	
	for(;;)
	{
//		switch(Status)
//		{
//			case 0:
//				ui_ServoAngle[0] = 90;
//				ui_ServoAngle[1] = 45;
//				ui_ServoAngle[2] = 130;
////				if(g_ButtonStatus[0] == true)
////					Status=1;
//				break;
//			case 1:
//				ui_ServoAngle[0] = 0;
//				ui_ServoAngle[1] = 45;
//				ui_ServoAngle[2] = 130;
////				if(g_ButtonStatus[0] == true)
////					Status=3;
//				break;
//			case 2:
//				ui_ServoAngle[0] = 0;
//				ui_ServoAngle[1] = 135;
//				ui_ServoAngle[2] = 130;
////				if(g_ButtonStatus[0] == true)
////					Status=5;
//				break;
//			case 3:
//				ui_ServoAngle[0] = 0;
//				ui_ServoAngle[1] = 135;
//				ui_ServoAngle[2] = 40;
////				if(g_ButtonStatus[0] == true)
////					Status=7;
//				break;
//			case 7:
////				if(g_ButtonStatus[0] == false)
////					Status=0;
//				break;
//			}
		
		
		
		
		f_Servo_Set_Angle(PWM1, ui_ServoAngle[0]);
		f_Servo_Set_Angle(PWM2, ui_ServoAngle[1]);
		f_Servo_Set_Angle(PWM3, ui_ServoAngle[2]);
		osDelay(50);
	}
}

void f_Servo_Init(void)
{
	HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
	HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);
	HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3);
//	HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_4);
//	HAL_TIM_PWM_Start(&htim8, TIM_CHANNEL_1);
//	HAL_TIM_PWM_Start(&htim8, TIM_CHANNEL_2);
}


void f_Servo_Set_Angle(uint8_t us_pwm, uint16_t ui_Angle)
{
	if(us_pwm>=1 &&us_pwm<=6 && ui_Angle<=360)
	{
		switch(us_pwm)
		{
			case PWM1:
				__HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 500+ui_Angle*2000/180);
				break;
			case PWM2:
				__HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, 500+ui_Angle*2000/180);
				break;
			case PWM3:
				__HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, 500+ui_Angle*2000/180);
				break;
//			case PWM4:
//				__HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, 500+ui_Angle*2000/180);
//				break;
//			case PWM5:
//				__HAL_TIM_SET_COMPARE(&htim8, TIM_CHANNEL_1, 500+ui_Angle*2000/180);
//				break;
//			case PWM6:
//				__HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, 500+ui_Angle*2000/180);
//				break;
		}
	}
}




//·µ»Ø¶æ»ú½Ç¶È
uint16_t ui_GetServoAngle(uint8_t Servo)
{
	return ui_ServoAngle[Servo];
	
}

void ServoUp(uint8_t id)
{
	switch(id)
	{
		case 0:
			ui_ServoAngle[0] = 90;
			break;
		case 1:
			ui_ServoAngle[1] = 45;
			break;
		case 2:
			ui_ServoAngle[2] = 130;
			break;
	}
	
}

void ServoDown(uint8_t id)
{
	switch(id)
	{
		case 0:
			ui_ServoAngle[0] = 0;
			break;
		case 1:
			ui_ServoAngle[1] = 135;
			break;
		case 2:
			ui_ServoAngle[2] = 40;
			break;
	}
	
}

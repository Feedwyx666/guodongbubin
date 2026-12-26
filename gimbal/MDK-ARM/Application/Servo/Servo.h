#ifndef __SERVO_H
#define __SERVO_H

#include "main.h"


typedef enum
{
	PWM1 = 1,//TIM1 CH1
	PWM2 = 2,//TIM1 CH2
	PWM3 = 3,//TIM1 CH3
	PWM4 = 4,
	PWM5 = 5,
	PWM6 = 6,
} pwm_channel;

extern __IO uint8_t Status;
extern void f_Servo_Init(void);
extern void f_Servo_Set_Angle(uint8_t us_pwm, uint16_t ui_Angle);
extern uint16_t ui_GetServoAngle(uint8_t Servo);

extern void ServoUp(uint8_t id);
extern void ServoDown(uint8_t id);

#endif

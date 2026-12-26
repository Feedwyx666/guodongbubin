#include "Motor.h"
#include "FreeRTOS.h"
#include "task.h"
#include "cmsis_os.h"

chassis_para_t chassis_para;

void Motor_Task(void const * argument)
{
	/* 云台 C 板不控制底盘电机，保持休眠，禁止向 CAN1 发送 0x200 干扰双板通信 */
	(void)argument;
	chassis_para.chassis_mode = CHASSIS_NO_MOVE;
	for(;;)
	{
		osDelay(100);
	}
}

chassis_mode_e get_chassis_mode(void)
{
	return chassis_para.chassis_mode;
}

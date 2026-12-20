#include "dm4310_drv.h"
#include "dm_task.h"
#include "FreeRTOS.h"
#include "task.h"
#include "cmsis_os.h"
#include "math.h"
#include "user_lib.h"
#include "remote_control.h"

#define PI 3.14159265f
motor_t dm_motor_4340, dm_motor_4310;
fp32 theta;
const RC_ctrl_t *pm_GimbalRCPoint;
void DM_Motor_Task(void const * argument)
{
	
	dm_motor_4310.id = 1;          // 填你上位机里设的 CAN_ID
	dm_motor_4310.ctrl.mode = 1;   // 0:MIT  1:位置速度  2:速度

	dm_motor_4340.id = 2;
	dm_motor_4340.ctrl.mode = 1;
	osDelay(300);
	pm_GimbalRCPoint = get_remote_control_point();
//	dm4310_enable(&hcan2, &dm_motor_4340);
//	
//	pos_speed_ctrl(&hcan2, 2, -1.0f, 0.5);
//	osDelay(500);
	dm4310_enable(&hcan2, &dm_motor_4310);
	osDelay(10);
	dm4310_enable(&hcan2, &dm_motor_4340);
	for(;;)
	{
		
//		dm4310_disable(&hcan2, &dm_motor_4340);
//		pos_speed_ctrl(&hcan2, 2, -1.0f, 0.5);
		if(pm_GimbalRCPoint->rc.s[GLOBAL_STOP_CHANNEL] == RC_SW_DOWN)
		{
			dm4310_disable(&hcan2, &dm_motor_4310);
			osDelay(10);
			dm4310_disable(&hcan2, &dm_motor_4340);
			continue;
		}
		
		theta = rad_format(dm_motor_4310.para.pos + dm_motor_4340.para.pos);
		
		
		
		mit_ctrl(&hcan2, 2, -PI/2, 0.0f, 15.0f, 2.0f, -0.4f);
		osDelay(10);
		mit_ctrl(&hcan2, 1, PI/2, 0.0f, 15.0f, 2.0f, 0.0f);
		
		
		osDelay(10);
	}
	
}

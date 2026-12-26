#include "FreeRTOS.h"
#include "task.h"
#include "cmsis_os.h"
#include "main.h"

#include "OLED.h"
#include "CAN_receive.h"
#include "can.h"

extern CAN_HandleTypeDef hcan1;

extern int8_t percent; 

void OLED_Task(void const * argument)
{
	OLED_Init();

	for(;;)
	{
      const motor_measure_t *m = get_chassis_motor_measure_point(0);  // 电机1
#if 0
      uint32_t state = hcan1.State;      // CAN 状态
      uint32_t err   = hcan1.ErrorCode;  // CAN 错误码
      uint32_t err_flag;

      // 错误码映射成 1 位数字：0=无错 1=未初始化 2=邮箱满 3=ACK无人应答 4=其他
      if      (err & HAL_CAN_ERROR_NOT_INITIALIZED) err_flag = 1;
      else if (err & HAL_CAN_ERROR_PARAM)           err_flag = 2;
      else if (err & HAL_CAN_ERROR_ACK)             err_flag = 3;
      else if (err != HAL_CAN_ERROR_NONE)           err_flag = 4;
      else                                          err_flag = 0;

	  // 第1行：CAN状态 0=RESET 1=READY(已启动) 2=LISTENING 5=ERROR
	  OLED_ShowNum(1, 1, state, 1);
	  // 第2行：错误标志 0=无错 1=未初始化 2=邮箱满 3=ACK无人应答 4=其他
	  OLED_ShowNum(2, 1, err_flag, 1);
	  // 第3行：电机1编码器值，手转会变=CAN通，一直0=CAN不通
	  OLED_ShowNum(3, 1, m->ecd, 4);
#endif

	  // 第1行：转速 rpm（带正负号）
	  OLED_ShowSignedNum(1, 1, m->speed_rpm, 5);
	  // 第2行：编码器位置 ecd（0~8191）
	  OLED_ShowNum(2, 1, m->ecd, 4);
	  // 第3行：给定电流（带正负号）
	  OLED_ShowSignedNum(3, 1, m->given_current, 6);
		
		

		OLED_ShowNum(4, 1, 0, 2);
		
		
		osDelay(50);
	}



}




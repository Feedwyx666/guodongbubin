#include "FreeRTOS.h"
#include "task.h"
#include "cmsis_os.h"
#include "main.h"
#include "Button.h"

static uint8_t b_LastKeyStatus = GPIO_PIN_SET, b_NowKeyStatus = false;
__IO bool g_Button_Status = false;



void ButtonScan_Task(void const * argument)
{
	for(;;)
	{
		b_NowKeyStatus = HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_12);
		if(b_NowKeyStatus == GPIO_PIN_RESET && b_LastKeyStatus == GPIO_PIN_SET)
		{
			g_Button_Status = true;
		}
		b_LastKeyStatus = b_NowKeyStatus;
		if(b_NowKeyStatus == GPIO_PIN_SET)
			g_Button_Status = false;
	
	
	
	
	
	
		osDelay(50);
		
		
	}
	
	
}

void f_ButtonLED_ON(void)
{
	
}

void f_ButtonLED_OFF(void)
{
	
}

#include "dm4310_drv.h"
#include "dm_task.h"
#include "FreeRTOS.h"
#include "task.h"
#include "cmsis_os.h"

motor_t dm_motor_4340, dm_motor_4310;
fp32 theta = 0.0f;
volatile dm_lift_state_e dm_lift_state = DM_STATE_DISABLED;
volatile fp32 dm_pitch_offset = 0.0f;

void DM_Motor_Task(void const * argument)
{
    /* 双板模式：达妙双关节已移至云台 C 板 CAN2 控制，底盘 CAN2 专职双板通信，
     * 底盘侧 DM_Motor_Task 保持休眠，禁止向底盘 CAN2 发送达妙控制帧。 */
    (void)argument;
    dm_lift_state = DM_STATE_DISABLED;
    for (;;)
    {
        osDelay(100);
    }
}

#include "Motor.h"
#include "FreeRTOS.h"
#include "task.h"
#include "cmsis_os.h"
#include "math.h"
#include "Gimbal_Task.h"

pid_type_def shoot_pid[4];
fp32 shoot_pid_param[3] = {SHOOT_MOTOR_PID_KP, SHOOT_MOTOR_PID_KI, SHOOT_MOTOR_PID_KD};
static const fp32 chassis_follow_pid_param[3] = {CHASSIS_FOLLOW_PID_KP, CHASSIS_FOLLOW_PID_KI, CHASSIS_FOLLOW_PID_KD};


int16_t i_MotorRPM[4];

const motor_measure_t *pm_Motor1;  // 电机id 1
const motor_measure_t *pm_Motor2;  // 电机id 2
const motor_measure_t *pm_Motor3;  // 电机id 3
const motor_measure_t *pm_Motor4;  // 电机id 4

const RC_ctrl_t *pm_ChassisRCPoint;


volatile uint16_t ui_SetShootRPM = 0;
volatile uint16_t ui_ShootRPM = InitialShootRPM;

int16_t SetSpeedX, SetSpeedY, SetSpeedW;
int16_t SetWheelSpeed1, SetWheelSpeed2, SetWheelSpeed3, SetWheelSpeed4;

chassis_para_t chassis_para;

static void f_ChassisInit(chassis_para_t *chassis_set_control_point);
static void f_CMDShootMotorCurrent(chassis_para_t *chassis_set_mode_point);
static void chassis_set_mode(chassis_para_t *chassis_set_mode_point);
static void chassis_set_speed(chassis_para_t *chassis_set_control_point);
static void chassis_calculate_wheelspeed(chassis_para_t *chassis_set_control_point);

void Motor_Task(void const * argument)
{
	f_ChassisInit(&chassis_para);
	for(;;)
	{
		pm_ChassisRCPoint = get_remote_control_point();
		chassis_set_mode(&chassis_para);
		
//		f_SetShootRPM();
		chassis_set_speed(&chassis_para);
		chassis_calculate_wheelspeed(&chassis_para);
		
		f_CMDShootMotorCurrent(&chassis_para);
		osDelay(1);
	}
	
}

static void f_ChassisInit(chassis_para_t *chassis_set_control_point)
{
	
	osDelay(500);
	
	pm_ChassisRCPoint = get_remote_control_point();
	
//	pm_Motor1 = get_chassis_motor_measure_point(0);
//	pm_Motor2 = get_chassis_motor_measure_point(1);
//	pm_Motor3 = get_chassis_motor_measure_point(2);
//	pm_Motor4 = get_chassis_motor_measure_point(3);
	
	chassis_set_control_point->chassis_motor[0].speed_rpm = get_chassis_motor_measure_point(0)->speed_rpm;
	chassis_set_control_point->chassis_motor[1].speed_rpm = get_chassis_motor_measure_point(1)->speed_rpm;
	chassis_set_control_point->chassis_motor[2].speed_rpm = get_chassis_motor_measure_point(2)->speed_rpm;
	chassis_set_control_point->chassis_motor[3].speed_rpm = get_chassis_motor_measure_point(3)->speed_rpm;
	
	PID_init(&chassis_set_control_point->chassis_motor[0].speed_pid, PID_POSITION, shoot_pid_param, SHOOT_MOTOR_MAX_OUT, SHOOT_MOTOR_MAX_IOUT);
	PID_init(&chassis_set_control_point->chassis_motor[1].speed_pid, PID_POSITION, shoot_pid_param, SHOOT_MOTOR_MAX_OUT, SHOOT_MOTOR_MAX_IOUT);
	PID_init(&chassis_set_control_point->chassis_motor[2].speed_pid, PID_POSITION, shoot_pid_param, SHOOT_MOTOR_MAX_OUT, SHOOT_MOTOR_MAX_IOUT);
	PID_init(&chassis_set_control_point->chassis_motor[3].speed_pid, PID_POSITION, shoot_pid_param, SHOOT_MOTOR_MAX_OUT, SHOOT_MOTOR_MAX_IOUT);
	PID_init(&chassis_set_control_point->follow_pid, PID_POSITION, chassis_follow_pid_param, CHASSIS_FOLLOW_MAX_OUT, CHASSIS_FOLLOW_MAX_IOUT);
	
	chassis_set_control_point->chassis_remote_point = get_remote_control_point();

	
}


// 无头模式：把左摇杆向量按云台相对角度旋转，得到车体系下的平移速度
static void chassis_headless_set_control(const int16_t *rc_ch, chassis_twist_t *chassis_speed_set_point,
											const fp32 *yaw_relatively_angle_point)
{
	fp32 alpha = atan2(-rc_ch[CHASSIS_X_CHANNEL]* 1.00f, rc_ch[CHASSIS_W_CHANNEL] * 1.00f);
	fp32 beta;
	
	alpha += PI;
	beta = *yaw_relatively_angle_point - alpha;
	if(beta > PI * 3 / 2)
		beta = 2 * PI - beta + PI / 2;
	else
		beta += PI / 2;

	chassis_speed_set_point->vx = sqrt(rc_ch[CHASSIS_W_CHANNEL] * rc_ch[CHASSIS_W_CHANNEL] * 1.00f
									+ rc_ch[CHASSIS_X_CHANNEL] * rc_ch[CHASSIS_X_CHANNEL] * 1.00f) * cos(beta);
	chassis_speed_set_point->vy = sqrt(rc_ch[CHASSIS_W_CHANNEL] * rc_ch[CHASSIS_W_CHANNEL] * 1.00f
									+ rc_ch[CHASSIS_X_CHANNEL] * rc_ch[CHASSIS_X_CHANNEL] * 1.00f) * sin(beta);
}

static void chassis_set_mode(chassis_para_t *chassis_set_mode_point)
{
	/* 遥控器接在云台 C 板，底盘通过 CAN2 (0x302) 接收拨杆与急停标志 */
	const gimbal_board_rx_t *up = get_gimbal_board_rx_point();

	if(up->s1 == RC_SW_UP)
		chassis_set_mode_point->chassis_mode = CHASSIS_HEADLESS;
	else if(up->s1 == RC_SW_MID)
		chassis_set_mode_point->chassis_mode = CHASSIS_NORMAL;
	else if(up->s1 == RC_SW_DOWN)
		chassis_set_mode_point->chassis_mode = CHASSIS_RECENTER;
	else
		chassis_set_mode_point->chassis_mode = CHASSIS_NO_MOVE;

	if(chassis_set_mode_point->chassis_mode == CHASSIS_HEADLESS && up->s0 == RC_SW_UP)
		chassis_set_mode_point->chassis_spin = SPIN_ON;
	else if(up->s0 != RC_SW_UP)
		chassis_set_mode_point->chassis_spin = SPIN_OFF;

	/* 最高优先级安全仲裁：云台端下电/遥控失联，或双板 CAN 通信超时 -> 强制断电 */
	if(board_rc_is_lost()
		|| up->safe_stop
		|| up->s0 == RC_SW_DOWN)
		chassis_set_mode_point->chassis_mode = CHASSIS_NO_MOVE;
}


static void chassis_set_speed(chassis_para_t *chassis_set_control_point)
{
	const fp32 *yaw_relatively_angle_point = get_gimbal_yaw_relative_angle_point();
	const gimbal_board_rx_t *up = get_gimbal_board_rx_point();
	switch(chassis_set_control_point->chassis_mode)
	{
		case CHASSIS_NO_MOVE:
			PID_clear(&chassis_set_control_point->follow_pid);
			chassis_set_control_point->chassis_speed_set.vx = 0;
			chassis_set_control_point->chassis_speed_set.vy = 0;
			chassis_set_control_point->chassis_speed_set.wz = 0;
			break;
		case CHASSIS_HEADLESS:
			PID_clear(&chassis_set_control_point->follow_pid);
			if(up->s0 == RC_SW_UP)
				chassis_set_control_point->spin = CHASSIS_SPIN_WZ;
			else
				chassis_set_control_point->spin = 0;
			chassis_set_control_point->rc_ch[0] = up->ch0;
			chassis_set_control_point->rc_ch[1] = 0;
			chassis_set_control_point->rc_ch[2] = up->ch2;
			chassis_set_control_point->rc_ch[3] = up->ch3;
			chassis_headless_set_control(chassis_set_control_point->rc_ch, &chassis_set_control_point->chassis_speed_set, yaw_relatively_angle_point);
			chassis_set_control_point->chassis_speed_set.wz = chassis_set_control_point->spin;
			break;
		case CHASSIS_NORMAL:
			PID_clear(&chassis_set_control_point->follow_pid);
			chassis_set_control_point->chassis_speed_set.vy = 0;
			chassis_set_control_point->chassis_speed_set.vx = up->ch3;
			chassis_set_control_point->chassis_speed_set.wz = up->ch2;
			break;
		case CHASSIS_RECENTER:
		{
			/* 底盘跟随模式：左摇杆按云台方向平移，底盘通过云台相对角 PID 自动对齐车头 */
			fp32 yaw_rel = *yaw_relatively_angle_point;
			if (yaw_rel > CHASSIS_FOLLOW_DEADZONE)       yaw_rel -= CHASSIS_FOLLOW_DEADZONE;
			else if (yaw_rel < -CHASSIS_FOLLOW_DEADZONE) yaw_rel += CHASSIS_FOLLOW_DEADZONE;
			else                                         yaw_rel = 0.0f;

			chassis_set_control_point->rc_ch[0] = up->ch0;
			chassis_set_control_point->rc_ch[1] = 0;
			chassis_set_control_point->rc_ch[2] = up->ch2;
			chassis_set_control_point->rc_ch[3] = up->ch3;
			chassis_headless_set_control(chassis_set_control_point->rc_ch, &chassis_set_control_point->chassis_speed_set, yaw_relatively_angle_point);

			chassis_set_control_point->chassis_speed_set.wz =
				CHASSIS_FOLLOW_DIR * PID_calc(&chassis_set_control_point->follow_pid, yaw_rel, 0.0f);
			break;
		}
		
	}
	
	
}

static void chassis_calculate_wheelspeed(chassis_para_t *chassis_set_control_point)
{

		chassis_set_control_point->chassis_motor[0].speed_rpm_set = chassis_set_control_point->chassis_speed_set.vx
																	+chassis_set_control_point->chassis_speed_set.vy
																	+CHASSIS_WZ_R*chassis_set_control_point->chassis_speed_set.wz;
		chassis_set_control_point->chassis_motor[1].speed_rpm_set = chassis_set_control_point->chassis_speed_set.vx
																	-chassis_set_control_point->chassis_speed_set.vy
																	+CHASSIS_WZ_R*chassis_set_control_point->chassis_speed_set.wz;
		chassis_set_control_point->chassis_motor[2].speed_rpm_set = -chassis_set_control_point->chassis_speed_set.vx
																	-chassis_set_control_point->chassis_speed_set.vy
																	+CHASSIS_WZ_R*chassis_set_control_point->chassis_speed_set.wz;
		chassis_set_control_point->chassis_motor[3].speed_rpm_set = -chassis_set_control_point->chassis_speed_set.vx
																	+chassis_set_control_point->chassis_speed_set.vy
																	+CHASSIS_WZ_R*chassis_set_control_point->chassis_speed_set.wz;

}

static void calculate_chassis_motor_current(chassis_para_t *chassis_set_mode_point)
{
	
		chassis_set_mode_point->chassis_motor[0].speed_rpm = get_chassis_motor_measure_point(0)->speed_rpm;
	chassis_set_mode_point->chassis_motor[1].speed_rpm = get_chassis_motor_measure_point(1)->speed_rpm;
	chassis_set_mode_point->chassis_motor[2].speed_rpm = get_chassis_motor_measure_point(2)->speed_rpm;
	chassis_set_mode_point->chassis_motor[3].speed_rpm = get_chassis_motor_measure_point(3)->speed_rpm;
	
	chassis_set_mode_point->chassis_motor[0].give_current = PID_calc(&chassis_set_mode_point->chassis_motor[0].speed_pid, 
												chassis_set_mode_point->chassis_motor[0].speed_rpm,
												CHASSIS_SPEED_K*chassis_set_mode_point->chassis_motor[0].speed_rpm_set);
	chassis_set_mode_point->chassis_motor[1].give_current = PID_calc(&chassis_set_mode_point->chassis_motor[1].speed_pid, 
												chassis_set_mode_point->chassis_motor[1].speed_rpm,
												CHASSIS_SPEED_K*chassis_set_mode_point->chassis_motor[1].speed_rpm_set);
	chassis_set_mode_point->chassis_motor[2].give_current = PID_calc(&chassis_set_mode_point->chassis_motor[2].speed_pid, 
												chassis_set_mode_point->chassis_motor[2].speed_rpm,
												CHASSIS_SPEED_K*chassis_set_mode_point->chassis_motor[2].speed_rpm_set);
	chassis_set_mode_point->chassis_motor[3].give_current = PID_calc(&chassis_set_mode_point->chassis_motor[3].speed_pid, 
												chassis_set_mode_point->chassis_motor[3].speed_rpm,
												CHASSIS_SPEED_K*chassis_set_mode_point->chassis_motor[3].speed_rpm_set);
	
	
}
static void f_CMDShootMotorCurrent(chassis_para_t *chassis_set_mode_point)
{
	if(chassis_set_mode_point->chassis_mode == CHASSIS_NO_MOVE || board_rc_is_lost())
	{
		CAN_cmd_shoot_motor(0,0,0,0);
		PID_clear(&chassis_set_mode_point->chassis_motor[0].speed_pid);
		PID_clear(&chassis_set_mode_point->chassis_motor[1].speed_pid);
		PID_clear(&chassis_set_mode_point->chassis_motor[2].speed_pid);
		PID_clear(&chassis_set_mode_point->chassis_motor[3].speed_pid);
		PID_clear(&chassis_set_mode_point->follow_pid);
	}
	else
	{
		calculate_chassis_motor_current(chassis_set_mode_point);
		CAN_cmd_shoot_motor(    chassis_set_mode_point->chassis_motor[0].give_current,
								chassis_set_mode_point->chassis_motor[1].give_current,
								chassis_set_mode_point->chassis_motor[2].give_current,
								chassis_set_mode_point->chassis_motor[3].give_current);
									
		
	}
	
}
chassis_mode_e get_chassis_mode(void)
{
	return chassis_para.chassis_mode;
}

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
//	const RC_ctrl_t *rc = chassis_set_mode_point->chassis_remote_point;

	// 注意 s 通道对应关系（见 remote_control.h）：
	//   CHASSIS_MODE_CHANNEL_1 = 0 -> rc.s[0] = 右拨杆
	//   CHASSIS_MODE_CHANNEL_2 = 1 -> rc.s[1] = 左拨杆
	//   拨杆取值：上 = 1，中 = 3，下 = 2

	// 左拨杆决定底盘模式
	if(pm_ChassisRCPoint->rc.s[CHASSIS_MODE_CHANNEL] == RC_SW_UP)
		chassis_set_mode_point->chassis_mode = CHASSIS_HEADLESS;
	else if(pm_ChassisRCPoint->rc.s[CHASSIS_MODE_CHANNEL] == RC_SW_MID)
		chassis_set_mode_point->chassis_mode = CHASSIS_NORMAL;
	else if(pm_ChassisRCPoint->rc.s[CHASSIS_MODE_CHANNEL] == RC_SW_DOWN)
		chassis_set_mode_point->chassis_mode = CHASSIS_RECENTER;

	// 右拨杆决定小陀螺，但只对无头模式生效（原逻辑：只有 s[1]==1 时才算 spin）
	if(chassis_set_mode_point->chassis_mode == CHASSIS_HEADLESS && pm_ChassisRCPoint->rc.s[GLOBAL_STOP_CHANNEL] == RC_SW_UP)
		
		chassis_set_mode_point->chassis_spin = SPIN_ON;
	else if(pm_ChassisRCPoint->rc.s[GLOBAL_STOP_CHANNEL] != RC_SW_UP)
		chassis_set_mode_point->chassis_spin = SPIN_OFF;

	// 右拨杆向下为断电，优先级最高，覆盖上面所有模式
	// 遥控器未连接（s[0]==0）或数据出错（RC_data_is_error）也一并判为断电，
	// 避免没有遥控信号时开机乱甩
	if(pm_ChassisRCPoint->rc.s[GLOBAL_STOP_CHANNEL] == RC_SW_DOWN
		|| rc_is_lost()
		|| RC_data_is_error())
		chassis_set_mode_point->chassis_mode = CHASSIS_NO_MOVE;
}


static void chassis_set_speed(chassis_para_t *chassis_set_control_point)
{
	const fp32 *yaw_relatively_angle_point = get_gimbal_yaw_relative_angle_point();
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
			if(chassis_set_control_point->chassis_remote_point->rc.s[GLOBAL_STOP_CHANNEL] == RC_SW_UP)
				chassis_set_control_point->spin = CHASSIS_SPIN_WZ;
			else
				chassis_set_control_point->spin = 0;
			chassis_set_control_point->rc_ch[0] = chassis_set_control_point->chassis_remote_point->rc.ch[0];
			chassis_set_control_point->rc_ch[1] = chassis_set_control_point->chassis_remote_point->rc.ch[1];
			chassis_set_control_point->rc_ch[2] = chassis_set_control_point->chassis_remote_point->rc.ch[2];
			chassis_set_control_point->rc_ch[3] = chassis_set_control_point->chassis_remote_point->rc.ch[3];
			chassis_headless_set_control(chassis_set_control_point->rc_ch, &chassis_set_control_point->chassis_speed_set, yaw_relatively_angle_point);
			chassis_set_control_point->chassis_speed_set.wz = chassis_set_control_point->spin;
			break;
		case CHASSIS_NORMAL:
			PID_clear(&chassis_set_control_point->follow_pid);
			chassis_set_control_point->chassis_speed_set.vy = 0;
			chassis_set_control_point->chassis_speed_set.vx = pm_ChassisRCPoint->rc.ch[CHASSIS_X_CHANNEL];
//			chassis_set_control_point->chassis_speed_set.vy = pm_ChassisRCPoint->rc.ch[CHASSIS_Y_CHANNEL];
			chassis_set_control_point->chassis_speed_set.wz = pm_ChassisRCPoint->rc.ch[CHASSIS_W_CHANNEL];
			break;
		case CHASSIS_RECENTER:
		{
			/* 底盘跟随模式：左摇杆按云台方向平移，底盘通过云台相对角 PID 自动对齐车头 */
			fp32 yaw_rel = *yaw_relatively_angle_point;
			if (yaw_rel > CHASSIS_FOLLOW_DEADZONE)       yaw_rel -= CHASSIS_FOLLOW_DEADZONE;
			else if (yaw_rel < -CHASSIS_FOLLOW_DEADZONE) yaw_rel += CHASSIS_FOLLOW_DEADZONE;
			else                                         yaw_rel = 0.0f;

			chassis_set_control_point->rc_ch[0] = chassis_set_control_point->chassis_remote_point->rc.ch[0];
			chassis_set_control_point->rc_ch[1] = chassis_set_control_point->chassis_remote_point->rc.ch[1];
			chassis_set_control_point->rc_ch[2] = chassis_set_control_point->chassis_remote_point->rc.ch[2];
			chassis_set_control_point->rc_ch[3] = chassis_set_control_point->chassis_remote_point->rc.ch[3];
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
//	pm_ChassisRCPoint = get_remote_control_point();

	
	
	if(rc_is_lost()  || pm_ChassisRCPoint->rc.s[GLOBAL_STOP_CHANNEL] == RC_SW_DOWN)		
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

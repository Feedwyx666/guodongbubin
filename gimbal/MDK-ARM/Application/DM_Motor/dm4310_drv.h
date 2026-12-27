#ifndef __DM4310_DRV_H__
#define __DM4310_DRV_H__

#include "main.h"
#include "can.h"

#define MIT_MODE        0x000
#define POS_MODE        0x100
#define SPEED_MODE      0x200

/* 默认 MIT 映射量程（向后兼容未单独配置 limit 的电机实例） */
#define P_MIN           (-12.5f)
#define P_MAX           (12.5f)
#define V_MIN           (-30.0f)
#define V_MAX           (30.0f)
#define KP_MIN          (0.0f)
#define KP_MAX          (500.0f)
#define KD_MIN          (0.0f)
#define KD_MAX          (5.0f)
#define T_MIN           (-10.0f)
#define T_MAX           (10.0f)

/* 达妙电机状态码（反馈帧字节0高4位） */
#define DM_STATE_CODE_DISABLED  0x00
#define DM_STATE_CODE_ENABLED   0x01
#define DM_STATE_CODE_ERR_MIN   0x08

/* 单电机独立 MIT 映射量程配置（解耦 DM4310 与 DM4340 的 PMAX/VMAX/TMAX） */
typedef struct
{
    float p_max;
    float v_max;
    float t_max;
    float kp_max;
    float kd_max;
} motor_limit_t;

/* 电机回传信息结构体 */
typedef struct
{
    int id;
    int state;
    int p_int;
    int v_int;
    int t_int;
    int kp_int;
    int kd_int;
    float pos;
    float vel;
    float tor;
    float Kp;
    float Kd;
    float Tmos;
    float Tcoil;
} motor_fbpara_t;

/* 电机参数设置结构体 */
typedef struct
{
    int8_t mode;
    float pos_set;
    float vel_set;
    float tor_set;
    float kp_set;
    float kd_set;
} motor_ctrl_t;

typedef struct
{
    int8_t id;
    uint8_t start_flag;
    volatile uint32_t last_rx_ms;
    motor_limit_t limit;
    motor_fbpara_t para;
    motor_ctrl_t ctrl;
    motor_ctrl_t cmd;
} motor_t;

extern motor_t dm_motor_4340, dm_motor_4310;

float uint_to_float(int x_int, float x_min, float x_max, int bits);
int float_to_uint(float x_float, float x_min, float x_max, int bits);

void dm4310_init_limit(motor_t *motor, float p_max, float v_max, float t_max, float kp_max, float kd_max);
uint8_t dm4310_is_online(const motor_t *motor, uint32_t timeout_ms);

void dm4310_ctrl_send(CAN_HandleTypeDef* hcan, motor_t *motor);
void dm4310_enable(CAN_HandleTypeDef* hcan, motor_t *motor);
void dm4310_disable(CAN_HandleTypeDef* hcan, motor_t *motor);
void dm4310_set(motor_t *motor);
void dm4310_clear_para(motor_t *motor);
void dm4310_clear_err(CAN_HandleTypeDef* hcan, motor_t *motor);
void dm4310_fbdata(motor_t *motor, uint8_t *rx_data);

void enable_motor_mode(CAN_HandleTypeDef* hcan, uint16_t motor_id, uint16_t mode_id);
void disable_motor_mode(CAN_HandleTypeDef* hcan, uint16_t motor_id, uint16_t mode_id);
void mit_ctrl(CAN_HandleTypeDef* hcan, uint16_t motor_id, float pos, float vel, float kp, float kd, float torq);
void mit_ctrl_motor(CAN_HandleTypeDef* hcan, const motor_t *motor, float pos, float vel, float kp, float kd, float torq);
void pos_speed_ctrl(CAN_HandleTypeDef* hcan, uint16_t motor_id, float pos, float vel);
void speed_ctrl(CAN_HandleTypeDef* hcan, uint16_t motor_id, float _vel);
void save_pos_zero(CAN_HandleTypeDef* hcan, uint16_t motor_id, uint16_t mode_id);
void clear_err(CAN_HandleTypeDef* hcan, uint16_t motor_id, uint16_t mode_id);

#endif /* __DM4310_DRV_H__ */

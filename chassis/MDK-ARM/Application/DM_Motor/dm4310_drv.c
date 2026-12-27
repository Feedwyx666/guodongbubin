#include "dm4310_drv.h"
#include "FreeRTOS.h"
#include "task.h"
#include "cmsis_os.h"
#include "math.h"

/**
  * @brief          线程/中断安全且带短时空闲邮箱等待的达妙 CAN 发送封装
  */
void canx_send_data(CAN_HandleTypeDef* hcan, uint16_t id, uint8_t *data, uint32_t len)
{
    CAN_TxHeaderTypeDef tx_msg;
    uint32_t send_mail_box;
    uint32_t wait_loops = 3000u; /* ~100us @ 168MHz，防双关节连发 + 1kHz 摩擦轮并发时邮箱满丢帧 */

    tx_msg.StdId = id;
    tx_msg.ExtId = 0u;
    tx_msg.IDE = CAN_ID_STD;
    tx_msg.RTR = CAN_RTR_DATA;
    tx_msg.DLC = len;
    tx_msg.TransmitGlobalTime = DISABLE;

    while (HAL_CAN_GetTxMailboxesFreeLevel(hcan) == 0u && wait_loops > 0u)
    {
        wait_loops--;
    }

    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    HAL_CAN_AddTxMessage(hcan, &tx_msg, data, &send_mail_box);
    if (!primask)
    {
        __enable_irq();
    }
}

void dm4310_init_limit(motor_t *motor, float p_max, float v_max, float t_max, float kp_max, float kd_max)
{
    if (motor == NULL)
    {
        return;
    }
    motor->limit.p_max  = p_max;
    motor->limit.v_max  = v_max;
    motor->limit.t_max  = t_max;
    motor->limit.kp_max = kp_max;
    motor->limit.kd_max = kd_max;
}

uint8_t dm4310_is_online(const motor_t *motor, uint32_t timeout_ms)
{
    if (motor == NULL || motor->last_rx_ms == 0u)
    {
        return 0u;
    }
    return ((uint32_t)(HAL_GetTick() - motor->last_rx_ms) <= timeout_ms) ? 1u : 0u;
}

void dm4310_enable(CAN_HandleTypeDef* hcan, motor_t *motor)
{
    switch (motor->ctrl.mode)
    {
        case 0:
            enable_motor_mode(hcan, (uint16_t)motor->id, MIT_MODE);
            break;
        case 1:
            enable_motor_mode(hcan, (uint16_t)motor->id, POS_MODE);
            break;
        case 2:
            enable_motor_mode(hcan, (uint16_t)motor->id, SPEED_MODE);
            break;
        default:
            break;
    }
}

void dm4310_disable(CAN_HandleTypeDef* hcan, motor_t *motor)
{
    switch (motor->ctrl.mode)
    {
        case 0:
            disable_motor_mode(hcan, (uint16_t)motor->id, MIT_MODE);
            break;
        case 1:
            disable_motor_mode(hcan, (uint16_t)motor->id, POS_MODE);
            break;
        case 2:
            disable_motor_mode(hcan, (uint16_t)motor->id, SPEED_MODE);
            break;
        default:
            break;
    }
    dm4310_clear_para(motor);
}

void dm4310_ctrl_send(CAN_HandleTypeDef* hcan, motor_t *motor)
{
    switch (motor->ctrl.mode)
    {
        case 0:
            mit_ctrl_motor(hcan, motor, motor->ctrl.pos_set, motor->ctrl.vel_set,
                           motor->ctrl.kp_set, motor->ctrl.kd_set, motor->ctrl.tor_set);
            break;
        case 1:
            pos_speed_ctrl(hcan, (uint16_t)motor->id, motor->ctrl.pos_set, motor->ctrl.vel_set);
            break;
        case 2:
            speed_ctrl(hcan, (uint16_t)motor->id, motor->ctrl.vel_set);
            break;
        default:
            break;
    }
}

void dm4310_set(motor_t *motor)
{
    motor->ctrl.kd_set  = motor->cmd.kd_set;
    motor->ctrl.kp_set  = motor->cmd.kp_set;
    motor->ctrl.pos_set = motor->cmd.pos_set;
    motor->ctrl.vel_set = motor->cmd.vel_set;
    motor->ctrl.tor_set = motor->cmd.tor_set;
}

void dm4310_clear_para(motor_t *motor)
{
    motor->cmd.kd_set   = 0.0f;
    motor->cmd.kp_set   = 0.0f;
    motor->cmd.pos_set  = 0.0f;
    motor->cmd.vel_set  = 0.0f;
    motor->cmd.tor_set  = 0.0f;

    motor->ctrl.kd_set  = 0.0f;
    motor->ctrl.kp_set  = 0.0f;
    motor->ctrl.pos_set = 0.0f;
    motor->ctrl.vel_set = 0.0f;
    motor->ctrl.tor_set = 0.0f;
}

void dm4310_clear_err(CAN_HandleTypeDef* hcan, motor_t *motor)
{
    switch (motor->ctrl.mode)
    {
        case 0:
            clear_err(hcan, (uint16_t)motor->id, MIT_MODE);
            break;
        case 1:
            clear_err(hcan, (uint16_t)motor->id, POS_MODE);
            break;
        case 2:
            clear_err(hcan, (uint16_t)motor->id, SPEED_MODE);
            break;
        default:
            break;
    }
}

void dm4310_fbdata(motor_t *motor, uint8_t *rx_data)
{
    float p_max = (motor->limit.p_max > 0.0f) ? motor->limit.p_max : P_MAX;
    float v_max = (motor->limit.v_max > 0.0f) ? motor->limit.v_max : V_MAX;
    float t_max = (motor->limit.t_max > 0.0f) ? motor->limit.t_max : T_MAX;

    motor->para.id    = (rx_data[0]) & 0x0F;
    motor->para.state = (rx_data[0]) >> 4;
    motor->para.p_int = (rx_data[1] << 8) | rx_data[2];
    motor->para.v_int = (rx_data[3] << 4) | (rx_data[4] >> 4);
    motor->para.t_int = ((rx_data[4] & 0xF) << 8) | rx_data[5];
    motor->para.pos   = uint_to_float(motor->para.p_int, -p_max, p_max, 16);
    motor->para.vel   = uint_to_float(motor->para.v_int, -v_max, v_max, 12);
    motor->para.tor   = uint_to_float(motor->para.t_int, -t_max, t_max, 12);
    motor->para.Tmos  = (float)(rx_data[6]);
    motor->para.Tcoil = (float)(rx_data[7]);
    motor->last_rx_ms = HAL_GetTick();
}

int float_to_uint(float x_float, float x_min, float x_max, int bits)
{
    if (x_float > x_max) x_float = x_max;
    if (x_float < x_min) x_float = x_min;
    float span = x_max - x_min;
    float offset = x_min;
    return (int)((x_float - offset) * ((float)((1 << bits) - 1)) / span);
}

float uint_to_float(int x_int, float x_min, float x_max, int bits)
{
    float span = x_max - x_min;
    float offset = x_min;
    return ((float)x_int) * span / ((float)((1 << bits) - 1)) + offset;
}

void enable_motor_mode(CAN_HandleTypeDef* hcan, uint16_t motor_id, uint16_t mode_id)
{
    uint8_t data[8] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFC};
    canx_send_data(hcan, motor_id + mode_id, data, 8);
}

void disable_motor_mode(CAN_HandleTypeDef* hcan, uint16_t motor_id, uint16_t mode_id)
{
    uint8_t data[8] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFD};
    canx_send_data(hcan, motor_id + mode_id, data, 8);
}

void save_pos_zero(CAN_HandleTypeDef* hcan, uint16_t motor_id, uint16_t mode_id)
{
    uint8_t data[8] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFE};
    canx_send_data(hcan, motor_id + mode_id, data, 8);
}

void clear_err(CAN_HandleTypeDef* hcan, uint16_t motor_id, uint16_t mode_id)
{
    uint8_t data[8] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFB};
    canx_send_data(hcan, motor_id + mode_id, data, 8);
}

void mit_ctrl(CAN_HandleTypeDef* hcan, uint16_t motor_id, float pos, float vel, float kp, float kd, float torq)
{
    uint8_t data[8];
    uint16_t pos_tmp, vel_tmp, kp_tmp, kd_tmp, tor_tmp;
    uint16_t id = motor_id + MIT_MODE;

    pos_tmp = (uint16_t)float_to_uint(pos,  P_MIN,  P_MAX,  16);
    vel_tmp = (uint16_t)float_to_uint(vel,  V_MIN,  V_MAX,  12);
    kp_tmp  = (uint16_t)float_to_uint(kp,   KP_MIN, KP_MAX, 12);
    kd_tmp  = (uint16_t)float_to_uint(kd,   KD_MIN, KD_MAX, 12);
    tor_tmp = (uint16_t)float_to_uint(torq, T_MIN,  T_MAX,  12);

    data[0] = (uint8_t)(pos_tmp >> 8);
    data[1] = (uint8_t)pos_tmp;
    data[2] = (uint8_t)(vel_tmp >> 4);
    data[3] = (uint8_t)(((vel_tmp & 0xFu) << 4) | (kp_tmp >> 8));
    data[4] = (uint8_t)kp_tmp;
    data[5] = (uint8_t)(kd_tmp >> 4);
    data[6] = (uint8_t)(((kd_tmp & 0xFu) << 4) | (tor_tmp >> 8));
    data[7] = (uint8_t)tor_tmp;

    canx_send_data(hcan, id, data, 8);
}

void mit_ctrl_motor(CAN_HandleTypeDef* hcan, const motor_t *motor, float pos, float vel, float kp, float kd, float torq)
{
    if (motor == NULL)
    {
        return;
    }

    float p_max  = (motor->limit.p_max  > 0.0f) ? motor->limit.p_max  : P_MAX;
    float v_max  = (motor->limit.v_max  > 0.0f) ? motor->limit.v_max  : V_MAX;
    float t_max  = (motor->limit.t_max  > 0.0f) ? motor->limit.t_max  : T_MAX;
    float kp_max = (motor->limit.kp_max > 0.0f) ? motor->limit.kp_max : KP_MAX;
    float kd_max = (motor->limit.kd_max > 0.0f) ? motor->limit.kd_max : KD_MAX;

    uint8_t data[8];
    uint16_t pos_tmp = (uint16_t)float_to_uint(pos,  -p_max, p_max,  16);
    uint16_t vel_tmp = (uint16_t)float_to_uint(vel,  -v_max, v_max,  12);
    uint16_t kp_tmp  = (uint16_t)float_to_uint(kp,    0.0f,  kp_max, 12);
    uint16_t kd_tmp  = (uint16_t)float_to_uint(kd,    0.0f,  kd_max, 12);
    uint16_t tor_tmp = (uint16_t)float_to_uint(torq, -t_max, t_max,  12);
    uint16_t id = (uint16_t)motor->id + MIT_MODE;

    data[0] = (uint8_t)(pos_tmp >> 8);
    data[1] = (uint8_t)pos_tmp;
    data[2] = (uint8_t)(vel_tmp >> 4);
    data[3] = (uint8_t)(((vel_tmp & 0xFu) << 4) | (kp_tmp >> 8));
    data[4] = (uint8_t)kp_tmp;
    data[5] = (uint8_t)(kd_tmp >> 4);
    data[6] = (uint8_t)(((kd_tmp & 0xFu) << 4) | (tor_tmp >> 8));
    data[7] = (uint8_t)tor_tmp;

    canx_send_data(hcan, id, data, 8);
}

void pos_speed_ctrl(CAN_HandleTypeDef* hcan, uint16_t motor_id, float pos, float vel)
{
    uint16_t id = motor_id + POS_MODE;
    uint8_t *pbuf = (uint8_t*)&pos;
    uint8_t *vbuf = (uint8_t*)&vel;
    uint8_t data[8];

    data[0] = *pbuf;
    data[1] = *(pbuf + 1);
    data[2] = *(pbuf + 2);
    data[3] = *(pbuf + 3);
    data[4] = *vbuf;
    data[5] = *(vbuf + 1);
    data[6] = *(vbuf + 2);
    data[7] = *(vbuf + 3);

    canx_send_data(hcan, id, data, 8);
}

void speed_ctrl(CAN_HandleTypeDef* hcan, uint16_t motor_id, float vel)
{
    uint16_t id = motor_id + SPEED_MODE;
    uint8_t *vbuf = (uint8_t*)&vel;
    uint8_t data[4];

    data[0] = *vbuf;
    data[1] = *(vbuf + 1);
    data[2] = *(vbuf + 2);
    data[3] = *(vbuf + 3);

    canx_send_data(hcan, id, data, 4);
}

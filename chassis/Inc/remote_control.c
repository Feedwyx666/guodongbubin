/**
  ****************************(C) COPYRIGHT 2019 DJI****************************
  * @file       remote_control.c/h
  * @brief      遥控器处理，遥控器是通过类似SBUS的协议传输，利用DMA传输方式节约CPU
  *             资源，利用串口空闲中断来拉起处理函数，同时提供一些掉线重启DMA，串口
  *             的方式保证热插拔的稳定性。
  * @note       该任务是通过串口中断启动，不是freeRTOS任务
  * @history
  *  Version    Date            Author          Modification
  *  V1.0.0     Dec-26-2018     RM              1. done
  *  V1.0.0     Nov-11-2019     RM              1. support development board tpye c
  *
  @verbatim
  ==============================================================================

  ==============================================================================
  @endverbatim
  ****************************(C) COPYRIGHT 2019 DJI****************************
  */

#include "remote_control.h"

#include "main.h"
#include <stdlib.h>
#include "string.h"
#include "main.h"   // HAL_GetTick()（失联检测计时用）

//#include "detect_task.h"



extern UART_HandleTypeDef huart3;
extern DMA_HandleTypeDef hdma_usart3_rx;


//取正函数
static int16_t RC_abs(int16_t value);
/**
  * @brief          remote control protocol resolution
  * @param[in]      sbus_buf: raw data point
  * @param[out]     rc_ctrl: remote control data struct point
  * @retval         none
  */
/**
  * @brief          遥控器协议解析
  * @param[in]      sbus_buf: 原生数据指针
  * @param[out]     rc_ctrl: 遥控器数据指
  * @retval         none
  */
static void sbus_to_rc(volatile const uint8_t *sbus_buf, RC_ctrl_t *rc_ctrl);

//remote control data
//遥控器控制变量（TEMP=0 当前帧，LAST=1 上一帧，修复原单结构体越界写内存 Bug）
RC_ctrl_t rc_ctrl[2];
//接收原始数据，为18个字节，给了42个字节长度，防止DMA传输越界
static uint8_t sbus_rx_buf[2][SBUS_RX_BUF_NUM];


/**
  * @brief          遥控器初始化
  * @param[in]      none
  * @retval         none
  */
void remote_control_init(void)
{
    RC_Init(sbus_rx_buf[0], sbus_rx_buf[1], SBUS_RX_BUF_NUM);
}

/**
  * @brief          获取遥控器数据指针
  * @param[in]      none
  * @retval         遥控器数据指针
  */
const RC_ctrl_t *get_remote_control_point(void)
{
    return &rc_ctrl[TEMP];
}

// ----------------------------------------------------------------------------
// 遥控器失联检测
// ----------------------------------------------------------------------------
volatile uint32_t rc_last_rx_ms = 0;

void rc_mark_alive(void)
{
    rc_last_rx_ms = HAL_GetTick();
}

uint8_t rc_is_lost(void)
{
    if (rc_last_rx_ms == 0)
    {
        return 1;
    }
    return (HAL_GetTick() - rc_last_rx_ms) > RC_LOST_TIMEOUT_MS;
}

static uint8_t rc_switch_is_valid(char sw)
{
    return (sw == RC_SW_UP || sw == RC_SW_MID || sw == RC_SW_DOWN) ? 1u : 0u;
}

//判断遥控器数据是否出错（含全部 5 个模拟通道与 2 个三档拨杆合法性校验）
uint8_t RC_data_is_error(void)
{
    if (RC_abs(rc_ctrl[TEMP].rc.ch[0]) > RC_CHANNAL_ERROR_VALUE)
    {
        goto error;
    }
    if (RC_abs(rc_ctrl[TEMP].rc.ch[1]) > RC_CHANNAL_ERROR_VALUE)
    {
        goto error;
    }
    if (RC_abs(rc_ctrl[TEMP].rc.ch[2]) > RC_CHANNAL_ERROR_VALUE)
    {
        goto error;
    }
    if (RC_abs(rc_ctrl[TEMP].rc.ch[3]) > RC_CHANNAL_ERROR_VALUE)
    {
        goto error;
    }
    if (RC_abs(rc_ctrl[TEMP].rc.ch[4]) > RC_CHANNAL_ERROR_VALUE)
    {
        goto error;
    }
    if (!rc_switch_is_valid(rc_ctrl[TEMP].rc.s[0]))
    {
        goto error;
    }
    if (!rc_switch_is_valid(rc_ctrl[TEMP].rc.s[1]))
    {
        goto error;
    }
    return 0;

error:
    memset(&rc_ctrl[TEMP], 0, sizeof(RC_ctrl_t));
    memset(&rc_ctrl[LAST], 0, sizeof(RC_ctrl_t));
    rc_ctrl[TEMP].rc.s[0] = RC_SW_DOWN;
    rc_ctrl[TEMP].rc.s[1] = RC_SW_DOWN;
    rc_ctrl[LAST].rc.s[0] = RC_SW_DOWN;
    rc_ctrl[LAST].rc.s[1] = RC_SW_DOWN;
    return 1;
}

void RC_rocker_drift_resolution(RC_ctrl_t *rc_ptr)
{
    /* ch[0] 与 ch[1] 在云台/达妙任务内已有无缝死区，此处统一消除底盘左摇杆 ch[2]/ch[3] 零漂蠕动 */
    if (RC_abs(rc_ptr->rc.ch[2]) < RC_MIN_LIMIT)
        rc_ptr->rc.ch[2] = 0;
    if (RC_abs(rc_ptr->rc.ch[3]) < RC_MIN_LIMIT)
        rc_ptr->rc.ch[3] = 0;
}

void slove_RC_lost(void)
{
    RC_restart(SBUS_RX_BUF_NUM);
}
void slove_data_error(void)
{
    RC_restart(SBUS_RX_BUF_NUM);
}


void keymouse_remote_set_mode(RC_ctrl_t *keymouse_remote_set_mode_point)
{
	if(abs(keymouse_remote_set_mode_point->rc.ch[0])>RC_MIN_LIMIT||
		abs(keymouse_remote_set_mode_point->rc.ch[1])>RC_MIN_LIMIT||
		abs(keymouse_remote_set_mode_point->rc.ch[2])>RC_MIN_LIMIT||
		abs(keymouse_remote_set_mode_point->rc.ch[3])>RC_MIN_LIMIT)
		keymouse_remote_set_mode_point->keymouse_remote_mode = REMOTE_MODE;		//遥控器模式
	else if(keymouse_remote_set_mode_point->mouse.x!=0||
		keymouse_remote_set_mode_point->mouse.y!=0)
		keymouse_remote_set_mode_point->keymouse_remote_mode = KEYMOUSE_MODE;		//键鼠模式
}


//串口中断
void USART3_IRQHandler(void)
{
    if(huart3.Instance->SR & UART_FLAG_RXNE)//接收到数据
    {
        __HAL_UART_CLEAR_PEFLAG(&huart3);
    }
    else if(USART3->SR & UART_FLAG_IDLE)
    {
        static uint16_t this_time_rx_len = 0;

        __HAL_UART_CLEAR_PEFLAG(&huart3);

        if ((hdma_usart3_rx.Instance->CR & DMA_SxCR_CT) == RESET)
        {
            /* Current memory buffer used is Memory 0 */
            __HAL_DMA_DISABLE(&hdma_usart3_rx);
            this_time_rx_len = SBUS_RX_BUF_NUM - hdma_usart3_rx.Instance->NDTR;
            hdma_usart3_rx.Instance->NDTR = SBUS_RX_BUF_NUM;
            hdma_usart3_rx.Instance->CR |= DMA_SxCR_CT;
            __HAL_DMA_ENABLE(&hdma_usart3_rx);

            if(this_time_rx_len == RC_FRAME_LENGTH)
            {
                RC_ctrl_t rc_bak[2];
                rc_bak[0] = rc_ctrl[0];
                rc_bak[1] = rc_ctrl[1];
                sbus_to_rc(sbus_rx_buf[0], rc_ctrl);
                if (!RC_data_is_error())
                {
                    rc_mark_alive();
                }
                else
                {
                    /* 单帧误码回滚，避免写脏 rc_ctrl 导致云台误触发 14ms 假急停低头 */
                    rc_ctrl[0] = rc_bak[0];
                    rc_ctrl[1] = rc_bak[1];
                }
            }
        }
        else
        {
            /* Current memory buffer used is Memory 1 */
            __HAL_DMA_DISABLE(&hdma_usart3_rx);
            this_time_rx_len = SBUS_RX_BUF_NUM - hdma_usart3_rx.Instance->NDTR;
            hdma_usart3_rx.Instance->NDTR = SBUS_RX_BUF_NUM;
            DMA1_Stream1->CR &= ~(DMA_SxCR_CT);
            __HAL_DMA_ENABLE(&hdma_usart3_rx);

            if(this_time_rx_len == RC_FRAME_LENGTH)
            {
                RC_ctrl_t rc_bak[2];
                rc_bak[0] = rc_ctrl[0];
                rc_bak[1] = rc_ctrl[1];
                sbus_to_rc(sbus_rx_buf[1], rc_ctrl);
                if (!RC_data_is_error())
                {
                    rc_mark_alive();
                }
                else
                {
                    /* 单帧误码回滚，避免写脏 rc_ctrl 导致云台误触发 14ms 假急停低头 */
                    rc_ctrl[0] = rc_bak[0];
                    rc_ctrl[1] = rc_bak[1];
                }
            }
        }
    }

}

//取正函数
static int16_t RC_abs(int16_t value)
{
    if (value > 0)
    {
        return value;
    }
    else
    {
        return -value;
    }
}

/**
  * @brief          遥控器协议解析
  * @param[in]      sbus_buf: 原生数据指针
  * @param[out]     rc_arr: 遥控器双缓冲结构体数组指针 (rc_arr[TEMP], rc_arr[LAST])
  * @retval         none
  */
static void sbus_to_rc(volatile const uint8_t *sbus_buf, RC_ctrl_t *rc_arr)
{
    if (sbus_buf == NULL || rc_arr == NULL)
    {
        return;
    }

    rc_arr[TEMP].rc.ch[0] = (int16_t)(((sbus_buf[0] | (sbus_buf[1] << 8)) & 0x07ff) - RC_CH_VALUE_OFFSET);
    rc_arr[TEMP].rc.ch[1] = (int16_t)((((sbus_buf[1] >> 3) | (sbus_buf[2] << 5)) & 0x07ff) - RC_CH_VALUE_OFFSET);
    rc_arr[TEMP].rc.ch[2] = (int16_t)((((sbus_buf[2] >> 6) | (sbus_buf[3] << 2) |
                                        (sbus_buf[4] << 10)) & 0x07ff) - RC_CH_VALUE_OFFSET);
    rc_arr[TEMP].rc.ch[3] = (int16_t)((((sbus_buf[4] >> 1) | (sbus_buf[5] << 7)) & 0x07ff) - RC_CH_VALUE_OFFSET);
    rc_arr[TEMP].rc.s[0]  = ((sbus_buf[5] >> 4) & 0x0003);
    rc_arr[TEMP].rc.s[1]  = ((sbus_buf[5] >> 4) & 0x000C) >> 2;
    rc_arr[TEMP].mouse.x  = (int16_t)(sbus_buf[6] | (sbus_buf[7] << 8));
    rc_arr[TEMP].mouse.y  = (int16_t)(sbus_buf[8] | (sbus_buf[9] << 8));
    rc_arr[TEMP].mouse.z  = (int16_t)(sbus_buf[10] | (sbus_buf[11] << 8));
    rc_arr[TEMP].mouse.press_l = sbus_buf[12];
    rc_arr[TEMP].mouse.press_r = sbus_buf[13];
    rc_arr[TEMP].rc.ch[4] = (int16_t)(((sbus_buf[16] | (sbus_buf[17] << 8)) & 0x07ff) - RC_CH_VALUE_OFFSET);

    *(uint16_t *)&rc_arr[TEMP].key[KEY_PRESS] = (uint16_t)(sbus_buf[14] | (sbus_buf[15] << 8));
    if (rc_arr[TEMP].key[KEY_PRESS].ctrl)
        rc_arr[TEMP].key[KEY_PRESS_WITH_CTRL] = rc_arr[TEMP].key[KEY_PRESS];
    else
        memset(&rc_arr[TEMP].key[KEY_PRESS_WITH_CTRL], 0, sizeof(Key_t));
    if (rc_arr[TEMP].key[KEY_PRESS].shift)
        rc_arr[TEMP].key[KEY_PRESS_WITH_SHIFT] = rc_arr[TEMP].key[KEY_PRESS];
    else
        memset(&rc_arr[TEMP].key[KEY_PRESS_WITH_SHIFT], 0, sizeof(Key_t));

    uint16_t key_now = rc_arr[TEMP].key[KEY_PRESS].keys,
        key_last = rc_arr[LAST].key[KEY_PRESS].keys,
        key_with_ctrl = rc_arr[TEMP].key[KEY_PRESS_WITH_CTRL].keys,
        key_with_shift = rc_arr[TEMP].key[KEY_PRESS_WITH_SHIFT].keys,
        key_last_with_ctrl = rc_arr[LAST].key[KEY_PRESS_WITH_CTRL].keys,
        key_last_with_shift = rc_arr[LAST].key[KEY_PRESS_WITH_SHIFT].keys;

    for (uint16_t i = 0, j = 0x1; i < 16; j <<= 1, i++)
    {
        if (i == 4 || i == 5)
            continue;
        if ((key_now & j) && !(key_last & j) && !(key_with_ctrl & j) && !(key_with_shift & j))
            rc_arr[TEMP].key_count[KEY_PRESS][i]++;
        if ((key_with_ctrl & j) && !(key_last_with_ctrl & j))
            rc_arr[TEMP].key_count[KEY_PRESS_WITH_CTRL][i]++;
        if ((key_with_shift & j) && !(key_last_with_shift & j))
            rc_arr[TEMP].key_count[KEY_PRESS_WITH_SHIFT][i]++;
    }

    RC_rocker_drift_resolution(&rc_arr[TEMP]);
    keymouse_remote_set_mode(&rc_arr[TEMP]);
    memcpy(&rc_arr[LAST], &rc_arr[TEMP], sizeof(RC_ctrl_t));
}


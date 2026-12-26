#include "FreeRTOS.h"
#include "task.h"
#include "cmsis_os.h"
#include "main.h"
#include "vofa.h"
#include "usart.h"
#include <string.h>

typedef __packed struct {
    float ch[10]; // 两个电机 转速x2 电流x2 反馈电流x2 设定转速x2  
    uint8_t tail[4];
} vofa_frame_t;

// 帧尾初始化一次就永远在最后，不用再动
static vofa_frame_t vofa_tx = { {0}, {0x00, 0x00, 0x80, 0x7F} };

void vofa_transmit(float *tx)
{
	if (huart6.gState != HAL_UART_STATE_READY)
        return;   // 上一帧 DMA 还没发完就直接跳过，防止改写正在发送的数据
	
//	vofa_tx.ch = *tx;
//	memcpy(vofa_tx.ch, tx, sizeof(vofa_tx.ch));   // 拷贝全部 8 个 float (32 字节)
	memcpy((void *)vofa_tx.ch, tx, sizeof(vofa_tx.ch));
	HAL_UART_Transmit_DMA(&huart6, (uint8_t *)&vofa_tx, sizeof(vofa_tx));
	
}


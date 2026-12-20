#include "FreeRTOS.h"
#include "task.h"
#include "cmsis_os.h"
#include "main.h"
#include "Shoot.h"
#include "remote_control.h"
#include <stdbool.h>
#include "Button.h"
#include "bsp_buzzer.h"
#include "Motor.h"

uint8_t us_LoadNumber = 0;
uint8_t us_CH3cnt = 0, us_ButtonCnt = 0;
uint8_t us_IDLEcnt = 0;


void f_Servo_Load(void);
void f_Servo_Reload(void);
#define DO   262   // 中音 do
  #define RE   294
  #define MI   330
  #define FA   349
  #define SOL  392
  #define LA   440
  #define SI   494
  #define DO_H 523   // 高音 do
  #define REST 0     // 休止符
  #define DO_H   523
#define RE_H   587
#define MI_H   659
#define FA_H   698
#define SOL_H  784
#define LA_H   880
#define SI_H   988
extern TIM_HandleTypeDef htim4;
void Buzzer_Music_Init(void)
  {
      __HAL_TIM_SET_PRESCALER(&htim4, 83);
      HAL_TIM_GenerateEvent(&htim4, TIM_EVENTSOURCE_UPDATE); // 让 PSC 立即生效
  }
  void Buzzer_Play(uint16_t freq, uint16_t dur_ms)
  {
      if (freq == 0) {                                  // 休止符 → 不响
          __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_3, 0);
      } else {
          uint32_t arr = 1000000UL / freq - 1;          // ARR = 1MHz/f - 1
          __HAL_TIM_SET_COUNTER(&htim4, 0);             // 清零计数，避免改 ARR 瞬间溢出
          __HAL_TIM_SET_AUTORELOAD(&htim4, arr);        // 设定频率
          __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_3, arr / 2); // 50% 占空比
      }
      osDelay(dur_ms);                                   // 响够时长
  }
  typedef struct { uint16_t freq; uint16_t dur; } Note_t;

  const Note_t Twinkle[] = {
      {DO,400},{DO,400},{SOL,400},{SOL,400},{LA,400},{LA,400},{SOL,800},
      {FA,400},{FA,400},{MI,400},{MI,400},{RE,400},{RE,400},{DO,800},
      {SOL,400},{SOL,400},{FA,400},{FA,400},{MI,400},{MI,400},{RE,800},
      {SOL,400},{SOL,400},{FA,400},{FA,400},{MI,400},{MI,400},{RE,800},
      {DO,400},{DO,400},{SOL,400},{SOL,400},{LA,400},{LA,400},{SOL,800},
      {FA,400},{FA,400},{MI,400},{MI,400},{RE,400},{RE,400},{DO,800},
  };

  const Note_t VexStart[] = {
    /* 集结号角：三短一长 */
    {SOL,150},{SOL,150},{SOL,150},{DO_H,500},
    {REST,150},

    /* 三连警告 + 第二声号角 */
    {SOL,150},{SOL,150},{SOL,150},{MI_H,500},
    {REST,150},

    /* 音阶快速上升 */
    {DO,120},{RE,120},{MI,120},{FA,120},
    {SOL,120},{LA,120},{SI,120},

    /* 爆发收尾 */
    {DO_H,800},

    /* 留一点尾巴，避免和后续操作撞音 */
    {REST,400},
};
  void Music_Play(const Note_t *song, uint16_t len)
  {
      for (uint16_t i = 0; i < len; i++) {
          Buzzer_Play(song[i].freq, song[i].dur);
          Buzzer_Play(REST, 20);      // 每个音之间留 20ms，避免糊成一片
      }
      __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_3, 0);   // 播完关蜂鸣器
  }
 
void Shoot_Task(void const * argument)
{
	Buzzer_Music_Init();
	Music_Play(VexStart, sizeof(VexStart)/sizeof(VexStart[0]));
	
	for(;;)
	{
		
		osDelay(100);
	}
}

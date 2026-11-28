// 外设启动与中断分发。
// GPIO / SPI2 / TIM1 / TIM4 的寄存器配置和中断优先级已由 CubeMX 生成，
// 这里只负责启动“1 kHz 控制节拍”和“TIM4_CH4 步进 PWM”，并把控制中断转给控制层。
#include "claw_port.h"
#include "claw.h"

extern TIM_HandleTypeDef htim1;
extern TIM_HandleTypeDef htim4;

void ClawPort_Start(void)
{
  // TIM4 只做硬件 PWM，不产生中断。CubeMX 默认会打开它的全局中断，
  // 这里关掉，否则空闲（CCR=0）时也会按 ARR 的频率不停进中断。
  HAL_NVIC_DisableIRQ(TIM4_IRQn);

  // 先把 STEP 占空比清零，保证上电/使能前引脚为低
  __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_4, 0U);
  (void)HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_4);

  (void)HAL_TIM_Base_Start_IT(&htim1);
}

// HAL 的中断处理器会调用这个回调：只有 TIM1 的 1 kHz 控制节拍需要中断，
// TIM4 是纯硬件 PWM，不产生中断。
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  if (htim->Instance == TIM1)
  {
    claw_update();
  }
}

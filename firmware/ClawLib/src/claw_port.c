// 启动 1 kHz 控制节拍和 TIM4_CH4 的步进 PWM；寄存器配置由 CubeMX 生成。
#include "claw_port.h"
#include "claw.h"

extern TIM_HandleTypeDef htim1;
extern TIM_HandleTypeDef htim4;

void ClawPort_Start(void)
{
  // TIM4 只做硬件 PWM，不需要中断，CubeMX 默认开着这里关掉
  HAL_NVIC_DisableIRQ(TIM4_IRQn);

  // 先让 STEP 为低，再开 PWM
  __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_4, 0U);
  (void)HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_4);

  (void)HAL_TIM_Base_Start_IT(&htim1);
}

// HAL 的中断处理器会调到这里，只有 TIM1 的控制节拍需要
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  if (htim->Instance == TIM1)
  {
    claw_update();
  }
}

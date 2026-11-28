// DRV8825 驱动层（硬件 PWM 版）。
// STEP 脉冲由 TIM4_CH4 直接输出，本文件只做三件事：
//   1. 把“带符号步频”换算成 TIM4 的 ARR / CCR（占空比固定 50%）；
//   2. 换向时先停脉冲、改 DIR、等建立时间；
//   3. EN 使能与关断。
#include "drv8825.h"
#include "motor_config.h"
#include "claw_port.h"
#include <math.h>

extern TIM_HandleTypeDef htim4;

static bool dir_forward = true;

// DIR 电平：正转取 CLAW_DIR_FORWARD_LEVEL，反转取反。
static void write_dir(bool forward)
{
  uint32_t level = forward ? (uint32_t)CLAW_DIR_FORWARD_LEVEL
                           : (uint32_t)(CLAW_DIR_FORWARD_LEVEL ? 0U : 1U);
  HAL_GPIO_WritePin(DRV_DIR_GPIO_Port, DRV_DIR_Pin,
                    level ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

// 占空比 0 = 输出恒低，等价于不发脉冲（定时器仍在计数，省去反复启停）。
static void pulses_off(void)
{
  __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_4, 0U);
}

void Drv8825_Init(void)
{
  pulses_off();
  write_dir(true);
  dir_forward = true;
}

void Drv8825_Enable(void)
{
  pulses_off(); // 先把 STEP 压低，再打开功率级
  HAL_GPIO_WritePin(DRV_EN_N_GPIO_Port, DRV_EN_N_Pin, GPIO_PIN_RESET);
}

void Drv8825_Disable(void)
{
  pulses_off();
  HAL_GPIO_WritePin(DRV_EN_N_GPIO_Port, DRV_EN_N_Pin, GPIO_PIN_SET);
}

// 有符号微步/秒 → TIM4 的 ARR/CCR。f = STEP_TIMER_HZ / (ARR+1)。
void Drv8825_SetRate(float steps_per_s)
{
  if (!isfinite(steps_per_s))
  {
    pulses_off();
    return;
  }

  float f = fabsf(steps_per_s);
  if (f > STEP_RATE_MAX)
    f = STEP_RATE_MAX;

  if (f < 0.5f) // 低于半个微步/秒视为停止
  {
    pulses_off();
    return;
  }

  // 换向：先停脉冲，改 DIR，留出 >650 ns 的建立时间（下面这段空转约 3 us）
  bool forward = (steps_per_s >= 0.0f);
  if (forward != dir_forward)
  {
    pulses_off();
    write_dir(forward);
    dir_forward = forward;
    for (volatile uint32_t i = 0U; i < 120U; ++i)
    {
    }
  }

  uint32_t arr = (uint32_t)((float)STEP_TIMER_HZ / f) - 1U;
  if (arr < 2U)
    arr = 2U; // 1 MHz 计数下最高约 500 kHz
  if (arr > 65535U)
    arr = 65535U; // 最低约 15 微步/秒

  __HAL_TIM_SET_AUTORELOAD(&htim4, arr);
  __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_4, (arr + 1U) / 2U);
}

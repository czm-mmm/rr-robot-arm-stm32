// DRV8825：STEP 由 TIM4_CH4 的硬件 PWM 输出，本层只换算 ARR/CCR 并管 DIR/EN。
#include "drv8825.h"
#include "motor_config.h"
#include "claw_port.h"
#include <math.h>

extern TIM_HandleTypeDef htim4;

static bool dir_forward = true;

// DIR 电平：正转取 CLAW_DIR_FORWARD_LEVEL，反转取反
static void write_dir(bool forward)
{
  uint32_t level = forward ? (uint32_t)CLAW_DIR_FORWARD_LEVEL : (uint32_t)(CLAW_DIR_FORWARD_LEVEL ? 0U : 1U);
  HAL_GPIO_WritePin(DRV_DIR_GPIO_Port, DRV_DIR_Pin, level ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

// 占空比 0 = 输出恒低，等于不发脉冲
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
  pulses_off(); // 先把 STEP 压低再开功率级
  HAL_GPIO_WritePin(DRV_EN_N_GPIO_Port, DRV_EN_N_Pin, GPIO_PIN_RESET);
}

void Drv8825_Disable(void)
{
  pulses_off();
  HAL_GPIO_WritePin(DRV_EN_N_GPIO_Port, DRV_EN_N_Pin, GPIO_PIN_SET);
}

// 有符号步频 → ARR/CCR，f = STEP_TIMER_HZ / (ARR+1)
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

  if (f < 0.5f) // 不到半步/秒直接当停
  {
    pulses_off();
    return;
  }

  // 换向：停脉冲 → 改 DIR → 空转约 3 us 满足 650 ns 建立时间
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
    arr = 65535U; // 最低约 15 步/秒

  __HAL_TIM_SET_AUTORELOAD(&htim4, arr);
  __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_4, (arr + 1U) / 2U);
}

#ifndef DRV8825_H
#define DRV8825_H

#include <stdbool.h>
#include <stdint.h>

// DRV8825 驱动层：STEP 由 TIM4_CH4 硬件输出，正步频 = 正转 = 合拢方向

void Drv8825_Init(void);                 // 停脉冲、DIR 置正转电平
void Drv8825_Enable(void);               // EN 拉低，允许输出
void Drv8825_Disable(void);              // EN 拉高，关断功率
void Drv8825_SetRate(float steps_per_s); // 带符号步频，0 = 停发脉冲

#endif

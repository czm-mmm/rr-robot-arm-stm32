#ifndef MOTOR_CTRL_H
#define MOTOR_CTRL_H

#include <stdbool.h>

// 内部接口：只保留对外门面真正用到的五个入口。

void Mc_Init(void);       // 关驱动、初始化内部状态
void Mc_Tick(void);       // 仅 TIM1 更新中断调用，1 kHz
bool Mc_StartClose(void); // 已夹住或忙时返回 false
bool Mc_StartOpen(void);  // 未建立零点或忙时返回 false
bool Mc_Zero(void);       // 把当前位置设为 0 点；未静止、夹持中或忙时返回 false

#endif

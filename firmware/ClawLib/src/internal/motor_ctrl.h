#ifndef MOTOR_CTRL_H
#define MOTOR_CTRL_H

#include <stdbool.h>

// 内部接口：只保留对外门面用到的入口

void Mc_Init(void);       // 关驱动、清内部状态
void Mc_Tick(void);       // 只给 TIM1 更新中断调，1 kHz
bool Mc_StartClose(void); // 夹持中或忙时返回 false
bool Mc_StartOpen(void);  // 没设 0 点或忙时返回 false
bool Mc_Zero(void);       // 把当前位置设为 0 点，要静止且没夹持

// 当前状态文本，指向静态常量，读到的永远是完整字符串
const char *Mc_InfoText(void);

#endif

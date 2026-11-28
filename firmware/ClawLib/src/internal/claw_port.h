#ifndef CLAW_PORT_H
#define CLAW_PORT_H

#include "main.h"
#include "stm32f1xx_hal.h"

// 引脚与 SPI 实例全部来自 CubeMX 生成的 main.h（Label 用 CLAW_* 前缀）。
#define CLAW_ENCODER_SPI SPI2
#define ENC_CS_N_GPIO_Port CLAW_CS_GPIO_Port
#define ENC_CS_N_Pin CLAW_CS_Pin
#define DRV_DIR_GPIO_Port CLAW_DIR_GPIO_Port
#define DRV_DIR_Pin CLAW_DIR_Pin
#define DRV_EN_N_GPIO_Port CLAW_EN_GPIO_Port
#define DRV_EN_N_Pin CLAW_EN_Pin

// 启动 TIM1 的 1 kHz 控制节拍和 TIM4_CH4 的步进 PWM。
void ClawPort_Start(void);

#endif

#ifndef __AS5600_H
#define __AS5600_H

#include "stm32f1xx_hal.h"
#include <stdint.h>

int16_t AS5600_Read(uint8_t sensor_num);

uint8_t AS5600_ReadTotalAngle(uint8_t id, float *angle);

#endif

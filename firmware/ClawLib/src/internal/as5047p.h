#ifndef AS5047P_H
#define AS5047P_H

#include <stdint.h>

typedef enum
{
  AS5047P_OK,
  AS5047P_SPI_ERROR,
  AS5047P_PARITY_ERROR,
  AS5047P_SENSOR_ERROR,
  AS5047P_MAGNET_ERROR
} AS5047P_Status;

// 控制中断里调用，校验通过才更新角度
AS5047P_Status AS5047P_FastRead(uint16_t *angle);

#endif

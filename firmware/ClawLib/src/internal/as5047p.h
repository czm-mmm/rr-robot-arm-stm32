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

// 控制中断内调用：四帧读取角度与 DIAAGC，检查奇偶校验、EF 和磁场诊断。
// 只有全部有效才更新角度，避免把错误帧当作位置。
AS5047P_Status AS5047P_FastRead(uint16_t *angle);

#endif

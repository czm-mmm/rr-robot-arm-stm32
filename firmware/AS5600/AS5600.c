// AS5600 磁编码器：把 12 位原始角度展开成可以超过 360° 的连续角度。
#include "AS5600.h"

extern I2C_HandleTypeDef hi2c1;
extern I2C_HandleTypeDef hi2c2;

// 每个编码器的状态，0 = 大臂，1 = 小臂
static uint16_t last_raw[2] = {0};     // 上一次的12位原始值
static int32_t total_count[2] = {0};   // 累加计数，一圈为4096
static uint8_t first_read[2] = {1, 1}; // 是否初次读取
static int16_t error[2] = {-60, 85};   // 零点偏移

// 读取原始值
int16_t AS5600_Read(uint8_t id)
{
  I2C_HandleTypeDef *hi2c = NULL;
  uint8_t data[2] = {0};

  if (id == 1)
  {
    hi2c = &hi2c1;
  }
  else if (id == 2)
  {
    hi2c = &hi2c2;
  }

  if (HAL_I2C_Mem_Read(hi2c, 0x36 << 1, 0x0C, I2C_MEMADD_SIZE_8BIT, data, 2, 100) != HAL_OK)
  {
    return -1;
  }

  return data[0] << 8 | data[1];
}

// 读取累计角度
uint8_t AS5600_ReadTotalAngle(uint8_t id, float *angle)
{
  int16_t raw;
  int32_t delta;
  uint8_t index;

  index = id - 1;

  raw = AS5600_Read(id);

  if (raw < 0)
  {
    return 0;
  }

  // 第一次读取，只建立初始位置
  if (first_read[index])
  {
    last_raw[index] = raw;
    total_count[index] = raw;
    first_read[index] = 0;
  }
  else
  {
    // 计算角度变化量
    delta = (int32_t)raw - last_raw[index];

		// 相邻两次之间如果超过半圈，认为跨了360度
    if (delta > 2048)
      delta -= 4096;
    else if (delta < -2048)
      delta += 4096;

    total_count[index] += delta;
    last_raw[index] = raw;
  }

  // 转换为累计角度+零点偏移
  *angle = (total_count[index] * 360.0f / 4096.0f) + error[index];

  return 1;
}

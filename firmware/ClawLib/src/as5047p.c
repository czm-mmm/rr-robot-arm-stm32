// AS5047P：SPI2 由夹爪独占，只在 1 kHz 控制中断里读。
#include "as5047p.h"
#include "claw_port.h"
#include <stdbool.h>

#define AS5047P_ANGLECOM 0x3FFFU
#define AS5047P_DIAAGC 0x3FFCU
#define AS5047P_NOP 0x0000U
#define AS5047P_READ_BIT 0x4000U
#define AS5047P_ERROR_FLAG 0x4000U
#define AS5047P_DATA_MASK 0x3FFFU
#define AS5047P_OFFSET_READY 0x0100U
#define AS5047P_DIAG_FAULTS 0x0E00U
#define SPI_POLL_LIMIT 2048U

// 64 个 NOP 约 1 us，给片选建立、保持和帧间隔留余量
static void chip_select_delay(void)
{
  for (uint32_t i = 0U; i < 64U; ++i)
  {
    __NOP();
  }
}

// 等待次数有上限，不依赖 SysTick
static bool wait_flag(uint32_t mask, bool set)
{
  for (uint32_t i = 0U; i < SPI_POLL_LIMIT; ++i)
  {
    uint32_t status = CLAW_ENCODER_SPI->SR;
    if (((status & mask) != 0U) == set)
    {
      return true;
    }
  }
  return false;
}

// 单帧读写，任何一步等不到都释放 CS，下次从新帧开始
static bool fast_frame(uint16_t command, uint16_t *reply)
{
  SPI_TypeDef *spi = CLAW_ENCODER_SPI;
  SET_BIT(spi->CR1, SPI_CR1_SPE);
  if (!wait_flag(SPI_SR_BSY, false) || !wait_flag(SPI_SR_TXE, true))
  {
    HAL_GPIO_WritePin(ENC_CS_N_GPIO_Port, ENC_CS_N_Pin, GPIO_PIN_SET);
    return false;
  }
  // 先读 DR 再读 SR，清掉残留数据和 OVR
  (void)spi->DR;
  (void)spi->SR;
  chip_select_delay();
  HAL_GPIO_WritePin(ENC_CS_N_GPIO_Port, ENC_CS_N_Pin, GPIO_PIN_RESET);
  chip_select_delay();
  *(__IO uint16_t *)&spi->DR = command;
  if (!wait_flag(SPI_SR_RXNE, true))
  {
    HAL_GPIO_WritePin(ENC_CS_N_GPIO_Port, ENC_CS_N_Pin, GPIO_PIN_SET);
    return false;
  }
  *reply = *(__IO uint16_t *)&spi->DR;
  if (!wait_flag(SPI_SR_BSY, false))
  {
    HAL_GPIO_WritePin(ENC_CS_N_GPIO_Port, ENC_CS_N_Pin, GPIO_PIN_SET);
    return false;
  }
  chip_select_delay();
  HAL_GPIO_WritePin(ENC_CS_N_GPIO_Port, ENC_CS_N_Pin, GPIO_PIN_SET);
  return true;
}

// 16 位折叠异或，结果 0 = 偶校验通过
static uint16_t parity(uint16_t value)
{
  value ^= value >> 8;
  value ^= value >> 4;
  value ^= value >> 2;
  value ^= value >> 1;
  return value & 1U;
}

static uint16_t read_command(uint16_t address)
{
  uint16_t command = AS5047P_READ_BIT | address;
  return command | (uint16_t)(parity(command) << 15);
}

// 先发命令，再用 NOP 时钟取回，避免拿到上一帧的数据
static bool read_register(uint16_t address, uint16_t *reply)
{
  uint16_t ignored;
  if (!fast_frame(read_command(address), &ignored))
  {
    return false;
  }
  return fast_frame(read_command(AS5047P_NOP), reply);
}

static AS5047P_Status check_reply(uint16_t reply)
{
  if (parity(reply) != 0U)
    return AS5047P_PARITY_ERROR;
  if ((reply & AS5047P_ERROR_FLAG) != 0U)
    return AS5047P_SENSOR_ERROR;
  return AS5047P_OK;
}

static AS5047P_Status read_angle(uint16_t *angle)
{
  uint16_t angle_reply, diag_reply;

  if (!read_register(AS5047P_ANGLECOM, &angle_reply))
  {
    return AS5047P_SPI_ERROR;
  }
  AS5047P_Status status = check_reply(angle_reply);
  if (status != AS5047P_OK)
  {
    return status;
  }

  if (!read_register(AS5047P_DIAAGC, &diag_reply))
  {
    return AS5047P_SPI_ERROR;
  }
  status = check_reply(diag_reply);
  if (status != AS5047P_OK)
  {
    return status;
  }

  if ((diag_reply & AS5047P_OFFSET_READY) == 0U ||
      (diag_reply & AS5047P_DIAG_FAULTS) != 0U)
  {
    return AS5047P_MAGNET_ERROR;
  }

  // 两组都有效才更新位置，失败时调用方沿用旧值
  *angle = angle_reply & AS5047P_DATA_MASK;
  return AS5047P_OK;
}

AS5047P_Status AS5047P_FastRead(uint16_t *angle)
{
  return read_angle(angle);
}

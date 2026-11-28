// 最简控制层：
//   合拢 = 定速开环发步，500 ms 滑动窗口的平均速度低于阈值并连续确认后停止；
//   张开 = 梯形速度回到 0 点。
#include "motor_ctrl.h"
#include "motor_config.h"
#include "drv8825.h"
#include "as5047p.h"
#include "stm32f1xx_hal.h"
#include <math.h>

#define DT (1.0f / (float)CTRL_HZ)
// 500 ms / 10 ms = 50 个间隔，多留 1 个槽才能取到 50 次采样前的位置
#define WIN_SLOTS ((CLOSE_WIN_MS / CLOSE_SAMPLE_MS) + 1U)

typedef enum
{
  MC_IDLE = 0,
  MC_CLOSE,
  MC_OPEN
} McMode;

static volatile McMode mode;
static volatile bool zeroed_flag;
static volatile bool holding_flag;

static bool enc_known;
static uint16_t last_raw;
static int32_t turns;   // 编码器原始累计计数
static float rotor_now; // 方向对齐后的位置（合拢方向为正）
static float prev_rotor;
static float zero_rotor;
static float velocity; // rev/s，合拢方向为正
static float rate_cmd; // 微步/s

static uint32_t elapsed_ms;
static float win_buf[WIN_SLOTS];
static uint32_t win_idx;
static uint32_t win_ms;
static uint32_t win_fill;
static uint32_t slow_cnt;
static float open_start_err;

static float clampf(float v, float lim)
{
  if (v > lim)
    return lim;
  if (v < -lim)
    return -lim;
  return v;
}

static float slewf(float v, float goal, float step)
{
  return v + clampf(goal - v, step);
}

static float pos_turns(void)
{
  return (rotor_now - zero_rotor) / (float)ENC_CPR;
}

// 1 kHz 读取编码器：跨圈展开、方向对齐、速度低通。返回本拍是否有有效数据。
static bool read_encoder(void)
{
  uint16_t raw;
  AS5047P_Status status = AS5047P_FastRead(&raw);
  if (status != AS5047P_OK)
    return false;

  if (!enc_known)
  {
    turns = (int32_t)raw;
    last_raw = raw;
    rotor_now = (float)CLAW_ENCODER_SIGN * (float)turns;
    prev_rotor = rotor_now;
    velocity = 0.0f;
    enc_known = true;
    return true;
  }

  // 相邻有效采样间转动小于半圈，按半圈阈值修正跨圈
  int32_t delta = (int32_t)raw - (int32_t)last_raw;
  if (delta > (int32_t)(ENC_CPR / 2))
    delta -= (int32_t)ENC_CPR;
  if (delta < -(int32_t)(ENC_CPR / 2))
    delta += (int32_t)ENC_CPR;
  turns += delta;
  last_raw = raw;

  float rotor = (float)CLAW_ENCODER_SIGN * (float)turns;
  velocity += VEL_LPF_ALPHA * ((rotor - prev_rotor) / (float)ENC_CPR / DT - velocity);
  prev_rotor = rotor;
  rotor_now = rotor;
  return true;
}

void Mc_Init(void)
{
  mode = MC_IDLE;
  zeroed_flag = false;
  holding_flag = false;

  enc_known = false;
  last_raw = 0U;
  turns = 0;
  rotor_now = 0.0f;
  prev_rotor = 0.0f;
  zero_rotor = 0.0f;
  velocity = 0.0f;
  rate_cmd = 0.0f;

  elapsed_ms = 0U;
  win_idx = 0U;
  win_ms = 0U;
  win_fill = 0U;
  slow_cnt = 0U;
  open_start_err = 0.0f;

  Drv8825_Init();
}

// 合拢结束的统一出口：停步、保持使能（靠驱动器保持力矩夹住）。
static void close_stop(void)
{
  rate_cmd = 0.0f;
  Drv8825_SetRate(0.0f);
  mode = MC_IDLE;
  holding_flag = true;
}

void Mc_Tick(void)
{
  (void)read_encoder();

  if (mode == MC_IDLE)
  {
    Drv8825_SetRate(0.0f);
    return;
  }

  elapsed_ms++;

  if (mode == MC_CLOSE)
  {
    rate_cmd = slewf(rate_cmd, CLOSE_SPEED_RPS * (float)STEPS_PER_REV,
                     CLOSE_ACC_RPS2 * (float)STEPS_PER_REV * DT);
    Drv8825_SetRate(rate_cmd);

    // 每 CLOSE_SAMPLE_MS 记录一次位置；窗口填满前不做任何判定
    if (elapsed_ms - win_ms >= CLOSE_SAMPLE_MS)
    {
      win_ms = elapsed_ms;
      win_buf[win_idx] = rotor_now;
      win_idx = (win_idx + 1U) % WIN_SLOTS;
      if (win_fill < WIN_SLOTS)
        win_fill++;

      if (win_fill >= WIN_SLOTS)
      {
        // 环里最旧的一格就是 500 ms 前的位置
        float moved = fabsf(rotor_now - win_buf[win_idx]) / (float)ENC_CPR;
        float win_speed = moved / ((float)CLOSE_WIN_MS / 1000.0f);

        if (win_speed < CLOSE_WIN_RPS)
        {
          if (slow_cnt < CLOSE_SLOW_COUNT)
            slow_cnt++;
        }
        else
        {
          slow_cnt = 0U;
        }

        if (slow_cnt >= CLOSE_SLOW_COUNT)
        {
          close_stop();
          return;
        }
      }
    }

    if (elapsed_ms > CLOSE_MAX_MS)
    {
      close_stop();
      return;
    }
    return;
  }

  // MC_OPEN：梯形速度回零
  {
    float err = pos_turns(); // 正 = 合拢侧
    float ad = fabsf(err);
    float err_mm = ad * LEAD_SCREW_MM;

    if (err_mm <= OPEN_TOL_MM && fabsf(velocity) < OPEN_STOP_RPS)
    {
      rate_cmd = 0.0f;
      Drv8825_SetRate(0.0f);
      Drv8825_Disable(); // 回到 0 点后释放电机
      mode = MC_IDLE;
      holding_flag = false;
      return;
    }

    // 超时，或比起点还远（方向/零点不对）：停下，不报告到位
    if (elapsed_ms > OPEN_MAX_MS ||
        ad > fabsf(open_start_err) + OPEN_RUNAWAY_MM / LEAD_SCREW_MM)
    {
      rate_cmd = 0.0f;
      Drv8825_SetRate(0.0f);
      Drv8825_Disable();
      mode = MC_IDLE;
      holding_flag = false;
      return;
    }

    // 减速起点 = v²/(2a)；远处全速，进入这段后按 sqrt(2·a·d) 减速，到 0 正好停
    float brake_rev = (OPEN_SPEED_RPS * OPEN_SPEED_RPS) / (2.0f * OPEN_DECEL_RPS2);
    float cmd = (ad > brake_rev) ? OPEN_SPEED_RPS : sqrtf(2.0f * OPEN_DECEL_RPS2 * ad);
    cmd = (err > 0.0f) ? -cmd : cmd;

    rate_cmd = slewf(rate_cmd, cmd * (float)STEPS_PER_REV,
                     OPEN_ACC_RPS2 * (float)STEPS_PER_REV * DT);
    Drv8825_SetRate(rate_cmd);
  }
}

bool Mc_StartClose(void)
{
  uint32_t key = __get_PRIMASK();
  __disable_irq();
  bool ok = false;
  if (mode == MC_IDLE && !holding_flag)
  {
    // 还没设 0 点：把当前位置当作 0 点（张开参考），再继续合拢
    if (!zeroed_flag)
    {
      zero_rotor = rotor_now;
      zeroed_flag = true;
    }
    Drv8825_Enable();
    rate_cmd = 0.0f;
    elapsed_ms = 0U;
    win_ms = 0U;
    win_idx = 0U;
    win_fill = 0U;
    slow_cnt = 0U;
    holding_flag = false;
    mode = MC_CLOSE;
    ok = true;
  }
  __set_PRIMASK(key);
  return ok;
}

bool Mc_StartOpen(void)
{
  uint32_t key = __get_PRIMASK();
  __disable_irq();
  bool ok = false;
  if (mode == MC_IDLE && zeroed_flag)
  {
    Drv8825_Enable();
    rate_cmd = 0.0f;
    elapsed_ms = 0U;
    open_start_err = pos_turns();
    holding_flag = false;
    mode = MC_OPEN;
    ok = true;
  }
  __set_PRIMASK(key);
  return ok;
}

// 把当前位置记为 0 点。只在静止、未夹持时有效。
bool Mc_Zero(void)
{
  uint32_t key = __get_PRIMASK();
  __disable_irq();
  bool ok = false;
  if (mode == MC_IDLE && !holding_flag && fabsf(velocity) < OPEN_STOP_RPS)
  {
    zero_rotor = rotor_now;
    zeroed_flag = true;
    ok = true;
  }
  __set_PRIMASK(key);
  return ok;
}

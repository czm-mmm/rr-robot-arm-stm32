#ifndef CLAW_H
#define CLAW_H

#include <stdbool.h>

#ifdef __cplusplus
extern "C"
{
#endif

  // 所有命令统一返回：0 = 失败（没有接受），1 = 成功（已接受）
  typedef enum
  {
    CLAW_FAIL = 0,
    CLAW_SUCCESS = 1
  } ClawReply;

  // 配置 GPIO/SPI2/TIM1/TIM4 并启动 1 kHz 与 40 kHz 中断。
  void claw_init(void);

  // 把当前位置设为 0 点。先把爪子摆在张开位置、停稳，再调用。
  ClawReply claw_set_open_reference(void);

  // 以 CLOSE_SPEED_RPS 定速合拢，500 ms 窗口平均速度低于阈值并连续 10 次后停止。
  // 若还没设 0 点，会先把当前位置记为 0 点再合拢（第一次 CLOSE 前请把爪子摆在张开位置）。
  // 已处于夹持状态时返回 0，需要先 claw_open()。
  ClawReply claw_close(void);

  // 梯形速度回到 0 点，停稳后关驱动。未设 0 点时返回 0。
  ClawReply claw_open(void);

  // 由库的 TIM1_UP 中断独占调用，每 1 ms 一次。应用主循环不要调。
  void claw_update(void);

#ifdef __cplusplus
}
#endif

#endif

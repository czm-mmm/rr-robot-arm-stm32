#ifndef CLAW_H
#define CLAW_H

#include <stdbool.h>

#ifdef __cplusplus
extern "C"
{
#endif

  // 0 = 失败（没有接受），1 = 成功（已接受）
  typedef enum
  {
    CLAW_FAIL = 0,
    CLAW_SUCCESS = 1
  } ClawReply;

  // 启动 1 kHz 控制节拍和步进 PWM，不使能电机
  void claw_init(void);

  // 把当前位置设为 0 点，先停在张开位置再调
  ClawReply claw_set_open_reference(void);

  // 定速合拢，判停后保持力矩夹住；没设 0 点会先用当前位置当 0 点
  ClawReply claw_close(void);

  // 匀速回 0 点，到位后关驱动
  ClawReply claw_open(void);

  // 只给 TIM1 更新中断用，应用不要调
  void claw_update(void);

  // 状态文本：CLOSING / CLOSED / OPENING / OPENED / ENCODER ERROR
  const char *claw_info_text(void);

#ifdef __cplusplus
}
#endif

#endif

// 对外接口：统一返回 0（失败）/ 1（成功）。
#include "claw.h"
#include "claw_port.h"
#include "motor_ctrl.h"

static bool initialized;

void claw_init(void)
{
  if (initialized)
    return;

  Mc_Init();
  initialized = true;
  ClawPort_Start();
}

void claw_update(void)
{
  Mc_Tick();
}

ClawReply claw_close(void)
{
  if (!initialized)
    return CLAW_FAIL;
  return Mc_StartClose() ? CLAW_SUCCESS : CLAW_FAIL;
}

ClawReply claw_open(void)
{
  if (!initialized)
    return CLAW_FAIL;
  return Mc_StartOpen() ? CLAW_SUCCESS : CLAW_FAIL;
}

ClawReply claw_set_open_reference(void)
{
  if (!initialized)
    return CLAW_FAIL;
  return Mc_Zero() ? CLAW_SUCCESS : CLAW_FAIL;
}

const char *claw_info_text(void)
{
  return Mc_InfoText();
}

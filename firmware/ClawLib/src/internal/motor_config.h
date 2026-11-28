#ifndef MOTOR_CONFIG_H
#define MOTOR_CONFIG_H

// ===== 硬件参数 ========================================================
#define MOTOR_FULL_STEPS 200 // 1.8 度两相步进
#define DRV_MICROSTEP 16     // 必须与 DRV8825 的 M0/M1/M2 跳线一致
#define STEPS_PER_REV (MOTOR_FULL_STEPS * DRV_MICROSTEP)
#define ENC_CPR 16384      // AS5047P 14 位
#define LEAD_SCREW_MM 1.0f // 丝杆导程 mm/转

// ===== 定时 ============================================================
// STEP 由 TIM4_CH4 硬件 PWM 产生：ARR = STEP_TIMER_HZ / 步频。
// STEP_TIMER_HZ = 72 MHz / (PSC+1)，所以 CubeMX 里 TIM4 的 PSC 必须是 71。
#define STEP_TIMER_HZ 1000000U
#define CTRL_HZ 1000U          // TIM1 控制节拍
#define STEP_RATE_MAX 19000.0f // 微步/秒上限

// ===== 方向（唯二需要现场确认的参数） ==================================
// DIR 引脚取这个电平表示“正转 = 合拢”。按需求默认低电平。
#define CLAW_DIR_FORWARD_LEVEL 0
// 合拢过程中编码器计数是增加(+1)还是减少(-1)。
// 只影响 open() 回零的方向；若 open() 越走越远，把它改成 -1。
#define CLAW_ENCODER_SIGN -1

// ===== 合拢：定速发步 + 500 ms 滑动窗口测速判停 ========================
#define CLOSE_SPEED_RPS 1.50f // 合拢速度（4800 微步/秒）
#define CLOSE_ACC_RPS2 24.0f  // 起步斜坡（约 60 ms 到速）

// 唯一的判停判据：每 CLOSE_SAMPLE_MS 记录一次编码器位置，用最近
// CLOSE_WIN_MS 的位移算平均速度；低于 CLOSE_WIN_RPS 就计数，
// 连续 CLOSE_SLOW_COUNT 次确认后停。
#define CLOSE_SAMPLE_MS 10U // 采样周期
#define CLOSE_WIN_MS 500U   // 滑动窗口长度
#define CLOSE_WIN_RPS 0.03f // 窗口平均速度低于此值 = 已停住
#define CLOSE_SLOW_COUNT 2U // 连续确认次数
#define CLOSE_MAX_MS 15000U // 兜底：超时也停

// ===== 张开：梯形速度回到 0 点（全速 → 接近 0 点按减速曲线收口） ======
#define OPEN_SPEED_RPS 1.80f  // 回零全速（5760 微步/秒）
#define OPEN_ACC_RPS2 24.0f   // 加速（约 75 ms 到速）
#define OPEN_DECEL_RPS2 20.0f // 减速曲线，刹车距离 = v²/(2a) ≈ 0.08 mm
#define OPEN_TOL_MM 0.02f     // 到位窗口
#define OPEN_STOP_RPS 0.05f   // 到位时允许的残余速度
#define OPEN_MAX_MS 20000U    // 安全上限
#define OPEN_RUNAWAY_MM 0.50f // 比起点还远出这么多 = 方向反了，立即停

// ===== 状态 ============================================================
#define VEL_LPF_ALPHA 0.15f // 转速一阶低通

#endif
